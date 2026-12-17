from __future__ import annotations

import json
import socket
from dataclasses import dataclass

import numpy as np

try:
    from .telemetry_contracts import (
        GoalObservation,
        MotionCommand,
        NavState,
        PointCloud,
        PointTag,
        TelemetryPacket,
    )
except ImportError:
    from pc.telemetry_contracts import (  # pyright: ignore[reportMissingImports]
        GoalObservation,
        MotionCommand,
        NavState,
        PointCloud,
        PointTag,
        TelemetryPacket,
    )

__all__ = ["PCWifiReceiver", "ReceiverConfig"]


@dataclass
class ReceiverConfig:
    """Configuration for the UDP telemetry receiver."""

    bind_ip: str = "0.0.0.0"
    port: int = 5005
    timeout_s: float = 0.05
    buffer_size: int = 65535


class PCWifiReceiver:
    """UDP receiver that drains queued datagrams and returns only the latest valid TelemetryPacket."""

    def __init__(self, config: ReceiverConfig | None = None) -> None:
        self.config = config if config is not None else ReceiverConfig()
        self._sock: socket.socket | None = None

    def start(self) -> None:
        """Bind the UDP socket and configure receive timeout."""
        self.close()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            # Leave room for several large maps while Matplotlib is rendering.
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 512 * 1024)
            sock.bind((self.config.bind_ip, int(self.config.port)))
            sock.settimeout(self.config.timeout_s)
        except Exception:
            sock.close()
            raise
        self._sock = sock

    def receive(self) -> TelemetryPacket | None:
        """Wait up to timeout_s for a packet, drain queued packets, and return the latest valid one."""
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
                if decoded is not None and (
                    latest_valid is None or decoded.point_cloud.timestamp >= latest_valid.point_cloud.timestamp
                ):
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

    @staticmethod
    def _arena(data):
        """Ignore an invalid optional overlay without dropping the sensor frame."""
        if not isinstance(data, dict):
            return None
        shape = data.get("shape")
        if (not isinstance(shape, list) or len(shape) != 2 or
                any(type(n) is not int or not 1 <= n <= 48 for n in shape)):
            return None
        cells, target = data.get("cells"), data.get("target")
        if (not isinstance(cells, str) or len(cells) != shape[0]*shape[1]
                or set(cells)-set("012") or (target is not None and
                (type(target) is not int or not 0 <= target < len(cells)))):
            return None
        for key, length in (("size", 2), ("pose", 3), ("box", 3)):
            values = data.get(key)
            if (not isinstance(values, list) or len(values) != length or
                    any(type(v) not in (int, float) or not -100 < v < 100
                        or (key != "pose" and v < 0) for v in values)):
                return None
        if min(data["size"]) <= 0:
            return None
        return data

    @staticmethod
    def _decode_packet(raw: bytes) -> TelemetryPacket | None:
        """Decode and validate a UTF-8 JSON datagram into a TelemetryPacket."""
        try:
            payload = json.loads(raw.decode("utf-8"))
            if not isinstance(payload, dict):
                return None

            # 1. PointCloud (required)
            pc_raw = payload["point_cloud"]
            if not isinstance(pc_raw, dict):
                return None
            raw_ts = pc_raw["timestamp"]
            raw_xy = pc_raw["xy"]
            raw_tags = pc_raw["tags"]
            if not isinstance(raw_xy, list) or not isinstance(raw_tags, list):
                return None

            lines = pc_raw.get("lidar_lines")
            if lines is not None:
                if not isinstance(lines, list) or len(lines) > len(raw_xy):
                    return None
                for pair in lines:
                    if (not isinstance(pair, list) or len(pair) != 2 or pair[0] == pair[1]
                            or any(type(i) is not int or not 0 <= i < len(raw_tags)
                                   or raw_tags[i] != PointTag.OBSTACLE for i in pair)):
                        return None
                lines = tuple((a, b) for a, b in lines)
            if len(raw_xy) == 0 and len(raw_tags) == 0:
                point_cloud = PointCloud(np.empty((0, 4)), raw_ts, lines)
            else:
                xy = np.asarray(raw_xy, dtype=np.float64)
                tags = np.asarray(raw_tags, dtype=np.float64)
                if (
                    xy.ndim != 2
                    or np.size(xy, axis=1) != 2
                    or tags.ndim != 1
                    or len(xy) != len(tags)
                ):
                    return None
                pts = np.empty((len(xy), 4), dtype=np.float64)
                pts[:, :2] = xy
                pts[:, 2] = tags
                ages = np.asarray(pc_raw.get("age_ms", [0] * len(xy)), dtype=np.float64)
                if ages.shape != (len(xy),) or not np.isfinite(ages).all() or np.any(ages < 0):
                    return None
                pts[:, 3] = float(raw_ts) - ages * 1.e-3
                point_cloud = PointCloud(points=pts, timestamp=raw_ts, lidar_lines=lines)

            # 2. MotionCommand (optional)
            cmd_raw = payload.get("motion_command")
            if cmd_raw is None:
                motion_command = None
            elif isinstance(cmd_raw, dict):
                motion_command = MotionCommand(**cmd_raw)
            else:
                return None

            # 3. NavState (optional)
            nav_raw = payload.get("nav_state")
            if nav_raw is None:
                nav_state = None
            elif isinstance(nav_raw, str):
                nav_state = NavState(nav_raw)
            else:
                return None

            # 4. GoalObservation (optional)
            goal_raw = payload.get("goal")
            if goal_raw is None:
                goal = None
            elif isinstance(goal_raw, dict):
                goal = GoalObservation(**goal_raw)
            else:
                return None

            old = payload.get("remembered_goal")
            phase = payload.get("phase")
            if phase is not None and not isinstance(phase, str):
                return None
            return TelemetryPacket(
                remembered_goal=GoalObservation(**old) if isinstance(old, dict) else None,
                phase=phase,
                arena=PCWifiReceiver._arena(payload.get("arena")),
                point_cloud=point_cloud,
                motion_command=motion_command,
                nav_state=nav_state,
                goal=goal,
            )
        except (
            UnicodeDecodeError,
            json.JSONDecodeError,
            KeyError,
            TypeError,
            ValueError,
            OverflowError,
        ):
            return None
