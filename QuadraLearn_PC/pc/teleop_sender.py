"""PC-to-RPi keyboard teleoperation UDP sender library."""

from __future__ import annotations

import json
import math
import socket
import threading
import time
from collections.abc import Iterable
from dataclasses import dataclass
from typing import Any

__all__ = [
    "ALLOWED_TELEOP_KEYS",
    "PCTeleopSender",
    "TeleopSenderConfig",
]

ALLOWED_TELEOP_KEYS: frozenset[str] = frozenset(
    {
        "w",  # forward
        "s",  # backward
        "a",  # turn left (CCW)
        "d",  # turn right (CW)
    }
)


@dataclass
class TeleopSenderConfig:
    """Configuration for the PC-to-RPi UDP teleoperation sender."""

    rpi_ip: str
    port: int = 5006
    hz: float = 20.0

    def __post_init__(self) -> None:
        if not isinstance(self.rpi_ip, str) or not self.rpi_ip.strip():
            raise ValueError(f"rpi_ip must be a non-empty string, got {self.rpi_ip!r}")
        self.rpi_ip = self.rpi_ip.strip()

        if isinstance(self.port, bool) or not isinstance(self.port, int):
            raise TypeError(f"port must be an int, got {self.port!r}")
        if not (1 <= self.port <= 65535):
            raise ValueError(f"port must be between 1 and 65535, got {self.port!r}")

        if isinstance(self.hz, bool) or not isinstance(self.hz, (int, float)):
            raise TypeError(f"hz must be a finite float > 0, got {self.hz!r}")
        hz_val = float(self.hz)
        if not math.isfinite(hz_val) or hz_val <= 0.0:
            raise ValueError(f"hz must be finite and > 0, got {self.hz!r}")
        self.hz = hz_val


def _extract_char(key: Any) -> str | None:
    char = getattr(key, "char", None)
    if isinstance(char, str) and len(char) == 1:
        lowered = char.lower()
        if lowered in ALLOWED_TELEOP_KEYS:
            return lowered
    return None


class PCTeleopSender:
    """Sends held teleop keyboard states to the RPi over non-blocking UDP."""

    def __init__(self, config: TeleopSenderConfig) -> None:
        self.config = config
        self._sock: socket.socket | None = None
        self._lock = threading.Lock()
        self._held_keys: set[str] = set()
        self._stop_event = threading.Event()
        self._listener: Any = None
        self._thread: threading.Thread | None = None

    def connect(self) -> None:
        """Create and configure the non-blocking UDP socket."""
        if self._sock is not None:
            self.close()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setblocking(False)
        self._sock = sock

    def send_keys(self, keys: Iterable[str]) -> bool:
        """Filter keys to ALLOWED_TELEOP_KEYS and send one UTF-8 JSON UDP datagram."""
        if self._sock is None:
            return False

        try:
            filtered = {
                k.lower()
                for k in keys
                if isinstance(k, str) and k.lower() in ALLOWED_TELEOP_KEYS
            }
            payload = json.dumps(
                {"keys": sorted(filtered)}, separators=(",", ":"), allow_nan=False
            ).encode("utf-8")
            self._sock.sendto(payload, (self.config.rpi_ip, int(self.config.port)))
            return True
        except (OSError, TypeError, ValueError):
            return False

    def start(self, stop_event: threading.Event | None = None) -> None:
        """Start background keyboard capture and fixed-rate UDP transmission."""
        if self._thread is not None and self._thread.is_alive():
            return
        try:
            from pynput import keyboard  # type: ignore[import-not-found]
        except ImportError as exc:
            raise RuntimeError(
                "pynput is required for interactive keyboard teleop (pip install pynput)"
            ) from exc

        self._stop_event.clear()
        with self._lock:
            self._held_keys.clear()
        self.connect()

        def _on_press(key: Any) -> None:
            if key == keyboard.Key.esc:
                self._stop_event.set()
                if stop_event is not None:
                    stop_event.set()
                return
            ch = _extract_char(key)
            if ch is not None:
                with self._lock:
                    self._held_keys.add(ch)

        def _on_release(key: Any) -> None:
            ch = _extract_char(key)
            if ch is not None:
                with self._lock:
                    self._held_keys.discard(ch)

        period_s = 1.0 / self.config.hz

        def _tx_loop() -> None:
            while not self._stop_event.is_set() and (
                stop_event is None or not stop_event.is_set()
            ):
                t0 = time.monotonic()
                with self._lock:
                    snapshot = frozenset(self._held_keys)
                self.send_keys(snapshot)
                rem = period_s - (time.monotonic() - t0)
                if rem > 0.0:
                    self._stop_event.wait(rem)

        self._listener = keyboard.Listener(on_press=_on_press, on_release=_on_release)
        self._listener.start()
        self._thread = threading.Thread(
            target=_tx_loop, name="PCTeleopSender", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        """Stop background capture/tx, send one empty release packet, and close socket."""
        self._stop_event.set()
        thread, self._thread = self._thread, None
        if thread is not None:
            thread.join(timeout=1.0)
        listener, self._listener = self._listener, None
        if listener is not None:
            try:
                listener.stop()
            except Exception:
                pass
        with self._lock:
            self._held_keys.clear()
        self.send_keys(())
        self.close()

    def close(self) -> None:
        """Close the UDP socket cleanly (idempotent)."""
        sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    def __enter__(self) -> PCTeleopSender:
        self.connect()
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()
