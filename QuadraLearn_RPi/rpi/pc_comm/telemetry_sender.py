from __future__ import annotations

import json
import socket
from dataclasses import dataclass
from typing import Any

import numpy as np

try:
    from ..contracts import TelemetryPacket
except ImportError:
    from rpi.contracts import (  # pyright: ignore[reportMissingImports]
        TelemetryPacket,
    )

__all__ = ["RPiWifiSender", "SenderConfig"]


@dataclass
class SenderConfig:
    """Configuration for the RPi UDP telemetry sender."""

    pc_ip: str
    port: int = 5005


class RPiWifiSender:
    """Streams TelemetryPacket payloads to a PC over non-blocking UDP."""

    def __init__(self, config: SenderConfig) -> None:
        self.config = config
        self._sock: socket.socket | None = None
        self.latest_payload: dict[str, Any] | None = None
        self.last_error: str | None = None

    def connect(self) -> None:
        """Create and configure the non-blocking UDP socket."""
        if self._sock is not None:
            self.close()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setblocking(False)
        self._sock = sock

    def send(self, packet: TelemetryPacket) -> bool:
        """Serialize and send a TelemetryPacket over UDP.

        Returns True when ``sendto`` succeeds, or False if not connected or sending fails.
        """
        if self._sock is None or packet is None:
            return False

        pc = packet.point_cloud
        cmd = packet.motion_command
        nav_state = packet.nav_state
        goal = packet.goal

        try:
            payload: dict[str, Any] = {
                "point_cloud": {
                    "timestamp": pc.timestamp,
                    "xy": np.round(pc.xy, 4).tolist(),
                    "tags": pc.tags.astype(int).tolist(),
                    "age_ms": np.maximum(0, np.rint(1000 * (pc.timestamp - pc.timestamps))).astype(int).tolist(),
                },
                "motion_command": (
                    {
                        "forward_m_s": round(cmd.forward_m_s, 4),
                        "turn_rad_s": round(cmd.turn_rad_s, 4),
                        "timestamp": cmd.timestamp,
                        "source": cmd.source,
                    }
                    if cmd is not None
                    else None
                ),
                "nav_state": nav_state.value if nav_state is not None else None,
                "phase": packet.phase,
                "remembered_goal": (vars(packet.remembered_goal)
                                    if packet.remembered_goal is not None else None),
                "goal": (
                    {
                        "detected": goal.detected,
                        "x": round(goal.x, 4) if goal.x is not None else None,
                        "y": round(goal.y, 4) if goal.y is not None else None,
                        "marker_id": goal.marker_id,
                        "timestamp": goal.timestamp,
                    }
                    if goal is not None
                    else None
                ),
            }

            if packet.arena is not None:
                payload["arena"] = packet.arena
            if pc.lidar_lines is not None:
                payload["point_cloud"]["lidar_lines"] = pc.lidar_lines
            payload_bytes = json.dumps(
                payload, separators=(",", ":"), allow_nan=False
            ).encode("utf-8")
            # Published atomically for a PC requesting the last frame over HTTP.
            self.latest_payload = payload
            self._sock.sendto(payload_bytes, (self.config.pc_ip, int(self.config.port)))
            self.last_error = None
            return True
        except (OSError, ValueError, TypeError, OverflowError) as exc:
            self.last_error = f"{type(exc).__name__} {exc}"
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
