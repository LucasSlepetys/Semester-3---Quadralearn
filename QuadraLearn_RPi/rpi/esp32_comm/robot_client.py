"""Reusable Pi/PC client for the production ESP32 JSON router.

One worker owns the UART, matches replies and sends the advertised heartbeat.
It keeps running during terminal input and wait_for_completion(). No command is
retried automatically. Do not open the same port from another program.

Usage: robot = RobotClient('/dev/ttyUSB0'); robot.connect()
       reply = robot.get_imu(); print(reply.get('data')); robot.close()
Commands return the complete reply: check reply['accepted'] and reply['code'].
Acceptance is not movement completion; use status or wait_for_completion().
"""

import copy
import json
import queue
import threading
import time
from dataclasses import dataclass, field

from .robot_link import REPLY_TIMEOUT_S, RobotLink


@dataclass
class _Call:
    module: str
    command: str
    params: dict
    done: threading.Event = field(default_factory=threading.Event)
    reply: dict = None  # type: ignore
    error: Exception = None  # type: ignore
    request_id: int = None  # type: ignore


class RobotClient:
    """One controller connection; one application request at a time.

    This does not initialize locomotion on the Pi: the ESP32 robot application
    already initializes/updates it. connect() only reads info/status and starts
    heartbeats. Startup never prepares, starts, or resumes the robot.
    """

    def __init__(self, port, baud=115200):
        self.port_name = port
        self.baud = baud
        self.info = {}
        self._link = RobotLink()
        self._calls = queue.Queue(maxsize=1)
        self._request_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._error = None
        self._status = {}
        self._status_at = 0.0
        self._heartbeat_s = None
        self._last_heartbeat = 0.0

    def connect(self):
        """Open UART, learn firmware timing, start heartbeats and read status."""
        if self._thread and self._thread.is_alive():
            raise RuntimeError("Already connected.")
        self._link.connect(self.port_name, self.baud)
        self._error = None
        self._status = {}
        self._status_at = 0.0
        self._heartbeat_s = None
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._run, name="QuadraLearn UART", daemon=True
        )
        self._thread.start()
        try:
            reply = self.request("system", "get_info")
            if not reply["accepted"]:
                raise RuntimeError(reply["code"])
            self.info = reply["info"]
            interval = self.info["heartbeat_interval_us"] / 1e6
            timeout = self.info["heartbeat_timeout_us"] / 1e6
            if not 0 < interval < timeout:
                raise ValueError("Firmware advertised invalid heartbeat timing.")
            reply = self.request("system", "heartbeat")
            if not reply["accepted"]:
                raise RuntimeError(reply["code"])
            self._heartbeat_s = interval
            self.get_status()
        except Exception:
            self.close()
            raise

    def close(self):
        """Close the link; never automatically disable PWM or retry a command.

        Stop and wait before closing a normal session. Unexpected link loss is
        handled by the ESP32's existing hold policy; reconnect never resumes it.
        """
        self._stop.set()
        if self._thread:
            self._thread.join()
        else:
            self._link.close()

    def _check_connected(self):
        if self._error:
            raise ConnectionError(str(self._error)) from self._error
        if self._stop.is_set() or not self._thread or not self._thread.is_alive():
            raise ConnectionError(
                "Connect first; no commands are replayed after reconnecting."
            )

    def request(self, module, command, params=None):
        """Send one request and return its matching reply (including rejections).

        The envelope/id/newline are added here. For a future ESP32 Luna handler:
        request('luna', 'get_snapshot') uses exactly the same transport. Until
        that handler exists, the firmware returns COMM_UNKNOWN_MODULE.
        """
        if not isinstance(module, str) or not 1 <= len(module) <= 32:
            raise ValueError(
                "module must be a nonempty string of at most 32 characters."
            )
        if not isinstance(command, str) or not 1 <= len(command) <= 40:
            raise ValueError(
                "command must be a nonempty string of at most 40 characters."
            )
        if params is not None and not isinstance(params, dict):
            raise ValueError("params must be a dictionary.")
        # Freeze caller data and reject NaN before it reaches the worker.
        params = json.loads(
            json.dumps({} if params is None else params, allow_nan=False)
        )
        envelope = {
            "version": 1,
            "type": "request",
            "id": 4294967295,
            "module": module,
            "command": command,
            "params": params,
        }
        if len((json.dumps(envelope, separators=(",", ":")) + "\n").encode()) > 1024:
            raise ValueError("Request exceeds the ESP32 input capacity.")
        if not self._request_lock.acquire(blocking=False):
            raise RuntimeError(
                "Another request is waiting for its reply; send commands sequentially."
            )
        try:
            self._check_connected()
            call = _Call(module, command, params)
            self._calls.put_nowait(call)
            # Allow for an in-flight heartbeat plus this request's own deadline.
            if not call.done.wait(2 * REPLY_TIMEOUT_S + 1):
                self.close()  # Cancel any unsent work; never leave a delayed motion request.
                raise TimeoutError(
                    "No reply. Connection closed; read status after reconnecting."
                )
            if call.error:
                raise ConnectionError(str(call.error)) from call.error
            return call.reply
        finally:
            self._request_lock.release()

    def _remember_status(self, message):
        if message.get("module") != "locomotion" or "status" not in message:
            return
        status = message["status"]
        with self._state_lock:
            if self._status and status.get("boot_id") != self._status.get("boot_id"):
                raise ConnectionError(
                    "ESP32 restarted. Reconnect and inspect status; nothing was retried."
                )
            self._status = status
            self._status_at = time.monotonic()

    def _run(self):
        active = None
        last_was_heartbeat = False
        try:
            while not self._stop.is_set():
                for message in self._link.poll():
                    self._remember_status(message)
                    if message.get("type") != "reply":
                        continue
                    if active and message["id"] == active.request_id:
                        active.reply = message
                        active.done.set()
                        active = None
                    elif (
                        message.get("request_command") == "heartbeat"
                        and not message["accepted"]
                    ):
                        raise ConnectionError("Heartbeat rejected: " + message["code"])
                if self._link.pending is None and not self._stop.is_set():
                    now = time.monotonic()
                    due = (
                        self._heartbeat_s
                        and now - self._last_heartbeat >= self._heartbeat_s
                    )
                    # A slow reply must not cause endless heartbeats ahead of user work.
                    if due and (not last_was_heartbeat or self._calls.empty()):
                        self._link.request("system", "heartbeat")
                        self._last_heartbeat = now
                        last_was_heartbeat = True
                    else:
                        try:
                            active = self._calls.get_nowait()
                        except queue.Empty:
                            active = None
                        if active:
                            sent = self._link.request(
                                active.module, active.command, active.params
                            )
                            active.request_id = sent["id"]
                            last_was_heartbeat = (active.module, active.command) == (
                                "system",
                                "heartbeat",
                            )
                            if last_was_heartbeat:
                                self._last_heartbeat = now
                self._stop.wait(0.005)
        except Exception as error:
            self._error = error
        finally:
            self._stop.set()
            self._link.close()
            error = self._error or ConnectionError("Connection closed.")
            if active:
                active.error = error
                active.done.set()
            while not self._calls.empty():
                call = self._calls.get_nowait()
                call.error = error
                call.done.set()

    def latest_status(self):
        """Return (copied status, seconds since received). No new UART request.

        Reject old status in your own decisions; ESP32 timestamps cannot be
        subtracted from the Pi's clock. get_status() requests a current copy.
        """
        with self._state_lock:
            return copy.deepcopy(self._status), time.monotonic() - self._status_at

    def wait_for_completion(self, command, request_id, timeout_s=60):
        """Wait for a specific accepted operation; heartbeats keep running.

        OP_COMPLETED means the firmware sequence finished, not proof of physical
        balance. Timeout does not cancel motion. Inspect status and explicitly
        stop if needed. Do not wait on a rejected or ALREADY_* reply.
        """
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self._check_connected()
            status, _ = self.latest_status()
            records = status.get("command", {}).get(command, {})
            for name in ("latest", "last_finished"):
                record = records.get(name, {})
                if record.get("request_id") != request_id:
                    continue
                result = record.get("result")
                if result == "OP_COMPLETED":
                    return record
                if result in ("OP_FAILED", "OP_INTERRUPTED", "OP_SUPERSEDED"):
                    raise RuntimeError(f"{command}: {result} / {record.get('code')}")
            self._stop.wait(0.02)
        raise TimeoutError(
            f"{command} did not finish in time. It may still be active; inspect status."
        )

    # These methods use the same production functions as the existing robot UI.
    def get_status(self):
        """Return reply['status']: state, readiness, problems and operation progress."""
        return self.request("locomotion", "get_status")

    def prepare(self):
        """Operator supports robot first. Move smoothly to its configured stance."""
        return self.request("locomotion", "prepare")

    def confirm_on_floor(self):
        """Operator confirms placement on the floor after preparation completes."""
        return self.request("locomotion", "confirm_on_floor")

    def set_motion(self, forward_m_s, yaw_rate_rad_s):
        """Signed m/s (+forward), rad/s (+left turn). Zero lands without re-centring."""
        return self.request(
            "locomotion",
            "set_motion",
            {"forward_m_s": forward_m_s, "yaw_rate_rad_s": yaw_rate_rad_s},
        )

    def start(self):
        """Enable walking with the latest motion request, if firmware is ready."""
        return self.request("locomotion", "start")

    def stop(self):
        """Land and restore nominal stance; a new Start is required afterwards."""
        return self.request("locomotion", "stop")

    def disable_pwm(self):
        """Explicit operator action only; support robot before removing servo hold."""
        return self.request("locomotion", "disable_pwm")

    def get_feedback(self):
        """reply['data']['joint'][leg][joint]: value_rad, quality and age_us.

        Use only quality == 'VALID' and non-null age_us within your allowed age.
        age_us is at ESP32 reply creation; also account for transport/caching time.
        """
        return self.request("feedback", "get_snapshot")

    def get_imu(self):
        """reply['data']: robot-frame roll/pitch/yaw [rad], gyro [rad/s], quality/age.

        B: +x forward, +y left, +z up. Game yaw drifts; it is not compass north.
        A changed reference_epoch means yaw continuity must be re-established.
        Each needed reading must have quality 'VALID' and an acceptable age_us.
        """
        return self.request("imu", "get_snapshot")

    def get_foot_positions(self, leg=None, max_age_us=250000):
        """Measured FK in B, metres, foot-ball CENTRE (not contact/world position).

        leg=None returns all four; otherwise FL/FR/RL/RR. This age limit is the
        consumer's policy, not a robot setting. Check each foot's valid/code.
        """
        params = {"max_age_us": max_age_us}
        if leg is not None:
            params["leg"] = leg
        return self.request("kinematics", "get_foot_positions", params)
