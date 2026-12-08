from __future__ import annotations

import json
import math
import socket
from dataclasses import dataclass
from typing import Any

import numpy as np

# ============================================================================
# Configuration
# ============================================================================


@dataclass
class ReceiverConfig:
    """Configuration for the non-draining-safe UDP point cloud receiver."""

    bind_ip: str = "0.0.0.0"
    port: int = 5005
    timeout_s: float = 1.0
    buffer_size: int = 65535


# ============================================================================
# PC Wi-Fi UDP Receiver
# ============================================================================


class PCWifiReceiver:
    """UDP receiver that drains queued datagrams and returns only the latest snapshot."""

    def __init__(self, config: ReceiverConfig | None = None) -> None:
        self.config = config if config is not None else ReceiverConfig()
        self._sock: socket.socket | None = None

    @property
    def bound_port(self) -> int:
        """Return the bound local UDP port (useful when configured with port=0)."""
        if self._sock is not None:
            try:
                return int(self._sock.getsockname()[1])
            except OSError:
                pass
        return int(self.config.port)

    def start(self) -> None:
        """Bind the UDP socket and configure receive timeout."""
        self.close()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind((self.config.bind_ip, int(self.config.port)))
            sock.settimeout(self.config.timeout_s)
        except Exception:
            sock.close()
            raise
        self._sock = sock

    def receive_point_cloud(self) -> dict[str, Any] | None:
        """Wait for one packet up to timeout_s, drain any queued packets, and return the latest valid one."""
        sock = self._sock
        if sock is None:
            return None

        try:
            raw, _addr = sock.recvfrom(self.config.buffer_size)
        except (TimeoutError, BlockingIOError, OSError):
            return None

        latest_valid = self._decode_packet(raw)

        try:
            sock.setblocking(False)
            while True:
                try:
                    raw, _addr = sock.recvfrom(self.config.buffer_size)
                except (BlockingIOError, TimeoutError, OSError):
                    break
                decoded = self._decode_packet(raw)
                if decoded is not None:
                    latest_valid = decoded
        finally:
            if self._sock is sock:
                try:
                    sock.settimeout(self.config.timeout_s)
                except OSError:
                    pass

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

    # ------------------------------------------------------------------
    # Internal decoding
    # ------------------------------------------------------------------

    @staticmethod
    def _finite_float(value: Any) -> float | None:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return None
        try:
            num = float(value)
        except (TypeError, ValueError, OverflowError):
            return None
        return num if math.isfinite(num) else None

    @classmethod
    def _parse_goal(cls, raw_goal: Any) -> dict[str, Any] | None:
        if not isinstance(raw_goal, dict):
            return None
        detected = raw_goal.get("detected")
        if not isinstance(detected, bool):
            return None
        x = cls._finite_float(raw_goal.get("x"))
        y = cls._finite_float(raw_goal.get("y"))
        yaw = cls._finite_float(raw_goal.get("yaw"))
        timestamp = cls._finite_float(raw_goal.get("timestamp"))
        if x is None or y is None or yaw is None or timestamp is None:
            return None
        return {
            "detected": detected,
            "x": x,
            "y": y,
            "yaw": yaw,
            "timestamp": timestamp,
        }

    @classmethod
    def _parse_nav(cls, raw_nav: Any) -> dict[str, Any] | None:
        if not isinstance(raw_nav, dict):
            return None
        state = raw_nav.get("state")
        motion_phase = raw_nav.get("motion_phase")
        if not isinstance(state, str) or not isinstance(motion_phase, str):
            return None
        forward_m_s = cls._finite_float(raw_nav.get("forward_m_s"))
        turn_rad_s = cls._finite_float(raw_nav.get("turn_rad_s"))
        if forward_m_s is None or turn_rad_s is None:
            return None
        raw_scan = raw_nav.get("scan_time_remaining_s")
        if raw_scan is None:
            scan_remaining = 0.0
        else:
            scan_remaining = cls._finite_float(raw_scan)
            if scan_remaining is None:
                return None
        return {
            "state": state,
            "motion_phase": motion_phase,
            "forward_m_s": forward_m_s,
            "turn_rad_s": turn_rad_s,
            "scan_time_remaining_s": scan_remaining,
        }

    @classmethod
    def _decode_packet(cls, raw: bytes) -> dict[str, Any] | None:
        """Decode and strictly validate a UTF-8 JSON point cloud datagram."""
        try:
            payload = json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError, ValueError):
            return None

        if not isinstance(payload, dict):
            return None

        if "timestamp" not in payload or "xy" not in payload or "tags" not in payload:
            return None

        timestamp = cls._finite_float(payload["timestamp"])
        if timestamp is None:
            return None

        raw_xy = payload["xy"]
        if not isinstance(raw_xy, list):
            return None

        if len(raw_xy) == 0:
            xy = np.empty((0, 2), dtype=np.float64)
        else:
            for row in raw_xy:
                if not isinstance(row, list) or len(row) != 2:
                    return None
                if (
                    isinstance(row[0], bool)
                    or isinstance(row[1], bool)
                    or not isinstance(row[0], (int, float))
                    or not isinstance(row[1], (int, float))
                ):
                    return None
            try:
                xy = np.asarray(raw_xy, dtype=np.float64)
            except (TypeError, ValueError):
                return None
            if xy.ndim != 2 or xy.shape[1] != 2:
                return None
            if not np.isfinite(xy).all():
                return None

        raw_tags = payload["tags"]
        if not isinstance(raw_tags, list) or len(raw_tags) != xy.shape[0]:
            return None

        parsed_tags: list[int] = []
        for tag in raw_tags:
            tag_num = cls._finite_float(tag)
            if tag_num is None:
                return None
            tag_int = int(tag_num)
            if tag_int != tag_num or tag_int < -128 or tag_int > 127:
                return None
            parsed_tags.append(tag_int)

        tags = np.asarray(parsed_tags, dtype=np.int8).reshape(-1)
        goal = cls._parse_goal(payload.get("goal"))
        nav = cls._parse_nav(payload.get("nav"))
        return {
            "timestamp": timestamp,
            "xy": xy,
            "tags": tags,
            "goal": goal,
            "nav": nav,
        }
