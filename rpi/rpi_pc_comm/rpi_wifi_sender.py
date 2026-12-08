from __future__ import annotations

import json
import math
import socket
from dataclasses import dataclass
from typing import Any

import numpy as np


def _sanitize_finite_float(value: Any, decimals: int | None = None) -> float:
    """Return a finite Python float, falling back to 0.0 for invalid inputs."""
    if isinstance(value, (bool, np.bool_)):
        return 0.0
    try:
        num = float(value)
    except (TypeError, ValueError, OverflowError):
        return 0.0
    if not math.isfinite(num):
        return 0.0
    if decimals is not None:
        num = round(num, decimals)
    if num == 0.0:
        return 0.0
    return num


@dataclass
class SenderConfig:
    """Configuration for the RPi UDP point-cloud sender."""

    pc_ip: str
    port: int = 5005


class RPiWifiSender:
    """Streams MemorySnapshot-like point clouds to a PC over non-blocking UDP."""

    def __init__(self, config: SenderConfig) -> None:
        self.config = config
        self._sock: socket.socket | None = None

    def connect(self) -> None:
        """Create and configure the non-blocking UDP socket."""
        if self._sock is not None:
            self.close()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setblocking(False)
        self._sock = sock

    def send_point_cloud(
        self,
        snapshot: Any,
        goal_detection: dict[str, Any] | None = None,
        nav_output: Any = None,
        nav_debug: dict[str, Any] | None = None,
    ) -> bool:
        """Serialize and send a snapshot-like object over UDP.

        Returns True when ``sendto`` succeeds, False if not connected, invalid,
        or if sending fails with ``OSError``.
        """
        if self._sock is None or snapshot is None:
            return False

        try:
            raw_ts = snapshot.timestamp
            raw_xy = snapshot.xy
            raw_tags = snapshot.tags
        except AttributeError:
            return False

        if isinstance(raw_ts, bool):
            return False
        try:
            ts = float(raw_ts)
        except (TypeError, ValueError):
            return False
        if not math.isfinite(ts):
            ts = 0.0

        try:
            xy = np.asarray(raw_xy, dtype=np.float64)
            if xy.size == 0:
                xy = np.empty((0, 2), dtype=np.float64)
            elif xy.ndim != 2 or xy.shape[1] != 2:
                return False

            tags = np.asarray(raw_tags, dtype=np.int64).reshape(-1)
            if len(tags) != xy.shape[0]:
                return False

            if xy.shape[0] > 0:
                finite_mask = np.isfinite(xy).all(axis=1)
                xy = xy[finite_mask]
                tags = tags[finite_mask]

            xy_list = np.round(xy, 4).tolist()
            tags_list = [int(tag) for tag in tags.tolist()]
            payload: dict[str, Any] = {
                "timestamp": ts,
                "xy": xy_list,
                "tags": tags_list,
            }
            if isinstance(goal_detection, dict):
                payload["goal"] = {
                    "detected": bool(goal_detection.get("detected", False)),
                    "x": _sanitize_finite_float(goal_detection.get("x"), 4),
                    "y": _sanitize_finite_float(goal_detection.get("y"), 4),
                    "yaw": _sanitize_finite_float(goal_detection.get("yaw"), 4),
                    "timestamp": _sanitize_finite_float(
                        goal_detection.get("timestamp")
                    ),
                }
            if nav_output is not None or nav_debug is not None:
                nav_debug_dict = nav_debug if isinstance(nav_debug, dict) else {}
                raw_status = getattr(nav_output, "status", None)
                raw_status_value = getattr(raw_status, "value", None)
                debug_state = nav_debug_dict.get("state")
                if isinstance(raw_status_value, str):
                    state = raw_status_value
                elif isinstance(raw_status, str):
                    state = raw_status
                elif isinstance(debug_state, str):
                    state = debug_state
                else:
                    state = "UNKNOWN"

                raw_phase = nav_debug_dict.get("motion_phase")
                motion_phase = raw_phase if isinstance(raw_phase, str) else "UNKNOWN"

                raw_fwd = getattr(nav_output, "forward_m_s", None)
                if raw_fwd is None:
                    raw_fwd = nav_debug_dict.get("forward_m_s", 0.0)
                raw_turn = getattr(nav_output, "turn_rad_s", None)
                if raw_turn is None:
                    raw_turn = nav_debug_dict.get("turn_rad_s", 0.0)

                payload["nav"] = {
                    "state": state,
                    "motion_phase": motion_phase,
                    "forward_m_s": _sanitize_finite_float(raw_fwd, 4),
                    "turn_rad_s": _sanitize_finite_float(raw_turn, 4),
                    "scan_time_remaining_s": _sanitize_finite_float(
                        nav_debug_dict.get("scan_time_remaining_s", 0.0), 2
                    ),
                }
            payload_bytes = json.dumps(
                payload, separators=(",", ":"), allow_nan=False
            ).encode("utf-8")
            self._sock.sendto(payload_bytes, (self.config.pc_ip, int(self.config.port)))
            return True
        except (OSError, ValueError, TypeError, OverflowError):
            return False

    def close(self) -> None:
        """Close the UDP socket cleanly (idempotent)."""
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            finally:
                self._sock = None
