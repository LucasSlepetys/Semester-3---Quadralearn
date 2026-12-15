from __future__ import annotations

import errno
import json
import math
import socket
from dataclasses import dataclass
from typing import Any

__all__ = [
    "ALLOWED_TELEOP_KEYS",
    "RPiTeleopReceiver",
    "TeleopReceiverConfig",
    "trot_teleop_limits",
]

ALLOWED_TELEOP_KEYS: frozenset[str] = frozenset(
    {
        "w",  # forward
        "s",  # backward
        "a",  # turn left (CCW)
        "d",  # turn right (CW)
    }
)

_UDP_READ_BUFFER_BYTES = 65535


def trot_teleop_limits(settings: dict[str, Any], percent: int | None) -> tuple[float, float, int]:
    """Scale WASD using firmware-advertised SI limits. Gait changes use acknowledged HTTP.

    The latest-wins UDP reader deliberately cannot arm, stop or switch gaits.
    """
    pct = settings.get("initial_percent") if percent is None else percent
    if type(pct) is not int or not 1 <= pct <= 100:
        raise ValueError("Expected an integer speed percentage between 1 and 100")
    fwd, yaw = settings.get("forward_m_s"), settings.get("yaw_rad_s")
    for value in (fwd, yaw):
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError("Invalid or missing ESP32 trot limits")
    return fwd * (pct / 100), yaw * (pct / 100), pct


def _reject_json_constant(value: str) -> Any:
    raise ValueError(f"Non-standard JSON constant not allowed: {value!r}")


@dataclass
class TeleopReceiverConfig:
    """Configuration for the non-blocking RPi UDP teleoperation receiver."""

    bind_ip: str = "0.0.0.0"
    port: int = 5006
    max_packet_bytes: int = 1024

    def __post_init__(self) -> None:
        if not isinstance(self.bind_ip, str) or not self.bind_ip.strip():
            raise ValueError(
                f"bind_ip must be a non-empty string, got {self.bind_ip!r}"
            )
        self.bind_ip = self.bind_ip.strip()

        if isinstance(self.port, bool) or not isinstance(self.port, int):
            raise TypeError(f"port must be an int, got {self.port!r}")
        if not (0 <= self.port <= 65535):
            raise ValueError(f"port must be between 0 and 65535, got {self.port!r}")

        if isinstance(self.max_packet_bytes, bool) or not isinstance(
            self.max_packet_bytes, int
        ):
            raise TypeError(
                f"max_packet_bytes must be an int, got {self.max_packet_bytes!r}"
            )
        if self.max_packet_bytes <= 0:
            raise ValueError(
                f"max_packet_bytes must be > 0, got {self.max_packet_bytes!r}"
            )


class RPiTeleopReceiver:
    """Non-blocking UDP receiver that drains queued teleop key snapshots.

    Wire format (UTF-8 JSON): ``{"keys":["w","a"]}``.
    Acts as the sole network validation boundary for PC-to-RPi teleoperation.
    """

    def __init__(self, config: TeleopReceiverConfig | None = None) -> None:
        self.config = config if config is not None else TeleopReceiverConfig()
        self._sock: socket.socket | None = None

    @property
    def bound_port(self) -> int | None:
        """Return the local UDP port when started, or None if not bound."""
        if self._sock is None:
            return None
        try:
            return int(self._sock.getsockname()[1])
        except OSError:
            return None

    def start(self) -> None:
        """Bind the non-blocking UDP socket (idempotent if already started)."""
        if self._sock is not None:
            return
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind((self.config.bind_ip, self.config.port))
            sock.setblocking(False)
        except Exception:
            sock.close()
            raise
        self._sock = sock

    def receive_latest(self) -> frozenset[str] | None:
        """Drain all queued datagrams without blocking and return the newest valid key set."""
        sock = self._sock
        if sock is None:
            return None

        latest_valid: frozenset[str] | None = None
        while True:
            try:
                raw, _addr = sock.recvfrom(_UDP_READ_BUFFER_BYTES)
            except BlockingIOError:
                break
            except OSError as exc:
                if (
                    getattr(exc, "winerror", None) == 10040
                    or exc.errno == errno.EMSGSIZE
                ):
                    continue
                break

            if len(raw) > self.config.max_packet_bytes:
                continue

            parsed = self._decode_keys(raw)
            if parsed is not None:
                latest_valid = parsed

        return latest_valid

    def close(self) -> None:
        """Close the UDP socket cleanly (idempotent)."""
        sock = self._sock
        self._sock = None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    def __enter__(self) -> RPiTeleopReceiver:
        self.start()
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()

    @staticmethod
    def _decode_keys(raw: bytes) -> frozenset[str] | None:
        """Validate a UTF-8 JSON teleop datagram and filter to ALLOWED_TELEOP_KEYS."""
        try:
            payload = json.loads(
                raw.decode("utf-8"),
                parse_constant=_reject_json_constant,
            )
        except (UnicodeDecodeError, json.JSONDecodeError, ValueError):
            return None

        if not isinstance(payload, dict) or "keys" not in payload:
            return None

        raw_keys = payload["keys"]
        if not isinstance(raw_keys, list):
            return None

        valid_keys: set[str] = set()
        for item in raw_keys:
            if not isinstance(item, str):
                return None
            lowered = item.lower()
            if lowered in ALLOWED_TELEOP_KEYS:
                valid_keys.add(lowered)

        return frozenset(valid_keys)
