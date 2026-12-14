"""Normal PC/Pi JSON link: one request/reply at a time, no automatic retries.
Complete lines share one serial stream. This module owns no robot movement rules.
The controller learns heartbeat timing through system/get_info.
"""

import json
import time
from collections import deque

MAX_LINE_BYTES = 16384
REPLY_TIMEOUT_S = 5.0  # Client communication timeout, not a movement deadline.


def list_ports():
    from serial.tools import list_ports as ports

    return [port.device for port in ports.comports()]


class RobotLink:
    def __init__(self):
        self.port = None
        self.rx = bytearray()
        self.frames = deque()
        self.pending = None
        self.next_id = 1
        self.discard_line = False

    @property
    def connected(self):
        return self.port is not None

    def connect(self, name, baud):
        import serial

        self.close()
        port = serial.Serial(port=None, baudrate=baud, timeout=0, write_timeout=0)
        port.dtr = False
        port.rts = False
        port.port = name
        try:
            port.open()
            port.reset_input_buffer()
            # Wait for a brief quiet gap on RX so the UART re-syncs to true
            # start bits before the first request is sent.
            quiet_s = 0.03
            deadline = time.monotonic() + 0.60
            last_rx = time.monotonic()
            while time.monotonic() < deadline:
                waiting = port.in_waiting
                if waiting:
                    port.read(waiting)
                    last_rx = time.monotonic()
                elif time.monotonic() - last_rx >= quiet_s:
                    break
                time.sleep(0.005)
            port.reset_input_buffer()
        except Exception:
            port.close()
            raise
        self.port = port

    def close(self):
        if self.port is not None:
            self.port.close()
        self.port = None
        self.rx.clear()
        self.frames.clear()
        self.pending = None
        self.discard_line = False

    def request(self, module, command, params=None, urgent=False):
        if not self.connected:
            raise RuntimeError("Connect first.")
        if urgent:
            if (module, command) != ("locomotion", "disable_pwm"):
                raise ValueError(
                    "Only explicit Disable PWM may bypass a pending reply."
                )
            # Finish a partial line; discard wholly unsent work before the disable.
            self.frames = deque(frame for frame in self.frames if frame[1] > 0)
            self.pending = None
        if self.pending is not None:
            raise RuntimeError("Waiting for the previous immediate reply.")
        request_id = self.next_id
        self.next_id = 1 if request_id >= 4294967295 else request_id + 1
        message = {
            "version": 1,
            "type": "request",
            "id": request_id,
            "module": module,
            "command": command,
            "params": {} if params is None else params,
        }
        data = (
            json.dumps(message, separators=(",", ":"), allow_nan=False) + "\n"
        ).encode()
        if len(data) > 1024:  # ESP32 input capacity, including newline.
            raise ValueError("Request exceeds the ESP32's 1,024-byte line capacity.")
        self.frames.append([data, 0])
        self.pending = (request_id, module, command, time.monotonic())
        return message

    def feed(self, data):
        messages = []
        for value in data:
            if value == 10:
                raw = bytes(self.rx)
                self.rx.clear()
                if self.discard_line:
                    self.discard_line = False
                    continue
                try:
                    message = json.loads(raw)
                except (ValueError, UnicodeDecodeError):
                    continue  # Ignore ESP32 boot text.
                if not isinstance(message, dict):
                    continue
                if message.get("version") != 1:
                    raise ValueError(
                        "Unsupported protocol version. Use matching firmware and PC files."
                    )
                if message.get("type") == "reply":
                    if self.pending is None or message.get("id") != self.pending[0]:
                        continue
                    if message.get("module") != self.pending[1]:
                        raise ValueError("Reply names a different module.")
                    message["request_command"] = self.pending[2]
                    self.pending = None
                elif message.get("type") != "status":
                    continue
                messages.append(message)
            elif not self.discard_line:
                self.rx.append(value)
                if len(self.rx) > MAX_LINE_BYTES:
                    self.rx.clear()
                    self.discard_line = True
        return messages

    def poll(self):
        if not self.connected:
            return []
        if self.frames:
            frame = self.frames[0]
            assert self.port is not None
            count = self.port.write(frame[0][frame[1] : frame[1] + 512])
            frame[1] += count
            if frame[1] == len(frame[0]):
                self.frames.popleft()
        assert self.port is not None
        messages = self.feed(self.port.read(min(self.port.in_waiting, 8192)))
        if self.pending and time.monotonic() - self.pending[3] > REPLY_TIMEOUT_S:
            command = self.pending[2]
            self.close()
            raise TimeoutError(
                f"No reply to {command}. Reconnect and read status; the request was not retried."
            )
        return messages
