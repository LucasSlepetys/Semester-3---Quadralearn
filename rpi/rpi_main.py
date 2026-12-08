from __future__ import annotations

import argparse
import math
import time
from collections.abc import Mapping, Sequence
from typing import Any

import numpy as np

try:
    from rpi.contracts import GoalObservation, PointCloud, PointTag
    from rpi.point_memory.obstacle_memory import ObstacleMemory, ObstacleMemoryConfig
    from rpi.rpi_pc_comm.rpi_wifi_sender import RPiWifiSender, SenderConfig
    from rpi.search_algorithm.navigator import AutonomousNavigator, NavigationConfig
    from rpi.sensor_interfaces.camera_interface import CameraInterface
except ImportError:
    from contracts import (  # pyright: ignore[reportMissingImports]
        GoalObservation,
        PointCloud,
        PointTag,
    )
    from point_memory.obstacle_memory import (  # pyright: ignore[reportMissingImports]
        ObstacleMemory,
        ObstacleMemoryConfig,
    )
    from rpi_pc_comm.rpi_wifi_sender import (  # pyright: ignore[reportMissingImports]
        RPiWifiSender,
        SenderConfig,
    )
    from search_algorithm.navigator import (  # pyright: ignore[reportMissingImports]
        AutonomousNavigator,
        NavigationConfig,
    )
    from sensor_interfaces.camera_interface import (  # pyright: ignore[reportMissingImports]
        CameraInterface,
    )


def _is_finite_number(value: Any) -> bool:
    """Return True if value is a finite non-bool real scalar."""
    return (
        not isinstance(value, (bool, np.bool_))
        and isinstance(value, (int, float, np.integer, np.floating))
        and math.isfinite(float(value))
    )


def _camera_timestamp(goal_dict: Mapping[str, Any] | Any) -> float | None:
    """Return a finite camera timestamp from a goal dict, or None if invalid."""
    if not isinstance(goal_dict, Mapping):
        return None
    raw_ts = goal_dict.get("timestamp")
    if _is_finite_number(raw_ts):
        return float(raw_ts)
    return None


def _goal_dict_to_observation(
    goal_dict: Mapping[str, Any] | Any, cam_goal_ts: float | None
) -> GoalObservation:
    """Convert CameraInterface's goal dict into a GoalObservation contract."""
    ts = cam_goal_ts if cam_goal_ts is not None else 0.0
    if isinstance(goal_dict, Mapping) and bool(goal_dict.get("detected")):
        raw_x = goal_dict.get("x")
        raw_y = goal_dict.get("y")
        if _is_finite_number(raw_x) and _is_finite_number(raw_y):
            raw_id = goal_dict.get("marker_id")
            marker_id = (
                int(raw_id)
                if (
                    raw_id is not None
                    and not isinstance(raw_id, (bool, np.bool_))
                    and isinstance(raw_id, (int, np.integer))
                    and int(raw_id) >= 0
                )
                else None
            )
            return GoalObservation(
                detected=True,
                x=float(raw_x),
                y=float(raw_y),
                marker_id=marker_id,
                timestamp=ts,
            )
    return GoalObservation.not_detected(timestamp=ts)


def _boundary_to_point_cloud(
    raw_boundary: Sequence[tuple[float, float, str, float]] | None,
    cam_goal_ts: float | None,
) -> PointCloud | None:
    """Convert CameraInterface's raw boundary tuples into a PointCloud or None."""
    if not raw_boundary:
        return PointCloud.empty(cam_goal_ts) if cam_goal_ts is not None else None

    rows: list[tuple[float, float, float, float]] = []
    for raw_x, raw_y, label, raw_pt_ts in raw_boundary:
        if not (_is_finite_number(raw_x) and _is_finite_number(raw_y)):
            continue
        if _is_finite_number(raw_pt_ts):
            pt_ts = float(raw_pt_ts)
        elif cam_goal_ts is not None:
            pt_ts = cam_goal_ts
        else:
            continue
        tag = float(PointTag.OBSTACLE if label == "OBSTACLE" else PointTag.BOUNDARY)
        rows.append((float(raw_x), float(raw_y), tag, pt_ts))

    if not rows:
        return PointCloud.empty(cam_goal_ts) if cam_goal_ts is not None else None

    cloud_ts = cam_goal_ts if cam_goal_ts is not None else max(row[3] for row in rows)
    return PointCloud(points=np.array(rows, dtype=np.float64), timestamp=cloud_ts)


def _camera_latest_to_contracts(
    goal_dict: Mapping[str, Any] | Any,
    raw_boundary: Sequence[tuple[float, float, str, float]] | None,
) -> tuple[GoalObservation, PointCloud | None]:
    """Convert CameraInterface.get_latest() output to (GoalObservation, PointCloud | None)."""
    cam_goal_ts = _camera_timestamp(goal_dict)
    goal_obs = _goal_dict_to_observation(goal_dict, cam_goal_ts)
    camera_cloud = _boundary_to_point_cloud(raw_boundary, cam_goal_ts)
    return goal_obs, camera_cloud


def _goal_to_dict(goal_obs: GoalObservation) -> dict[str, Any]:
    """Convert a GoalObservation into the dict expected by RPiWifiSender."""
    gx = goal_obs.x if goal_obs.x is not None else 0.0
    gy = goal_obs.y if goal_obs.y is not None else 0.0
    return {
        "detected": goal_obs.detected,
        "x": gx,
        "y": gy,
        "yaw": math.atan2(gy, gx) if goal_obs.detected else 0.0,
        "timestamp": goal_obs.timestamp,
    }


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    """Parse command-line arguments for the RPi UDP streaming loop."""
    parser = argparse.ArgumentParser(
        description="Update ObstacleMemory on the RPi and stream snapshots over UDP."
    )
    parser.add_argument(
        "--pc-ip", type=str, required=True, help="Target PC IPv4 address."
    )
    parser.add_argument(
        "--port", type=int, default=5005, help="Target UDP port (default: 5005)."
    )
    parser.add_argument(
        "--hz", type=float, default=10.0, help="Loop frequency in Hz (default: 10.0)."
    )
    parser.add_argument(
        "--phase",
        type=int,
        choices=(1, 2),
        default=1,
        help="Avoidance phase: 1 = Walk-Stop-Turn, 2 = VFH+ (default: 1).",
    )
    args = parser.parse_args(argv)
    args.pc_ip = args.pc_ip.strip()
    if not args.pc_ip:
        parser.error("--pc-ip must not be empty")
    if not (1 <= args.port <= 65535):
        parser.error("--port must be between 1 and 65535")
    if not math.isfinite(args.hz) or args.hz <= 0.0:
        parser.error("--hz must be finite and > 0")
    return args


def run(
    pc_ip: str,
    port: int = 5005,
    hz: float = 10.0,
    phase: int = 1,
) -> None:
    """Run the ObstacleMemory, AutonomousNavigator, and WiFi streaming loop."""
    if not isinstance(pc_ip, str) or not pc_ip.strip():
        raise ValueError("pc_ip must be a non-empty string")
    pc_ip = pc_ip.strip()
    if isinstance(port, bool) or not isinstance(port, int) or not (1 <= port <= 65535):
        raise ValueError(f"port must be between 1 and 65535, got {port!r}")
    if (
        isinstance(hz, bool)
        or not isinstance(hz, (int, float))
        or not math.isfinite(hz)
        or hz <= 0.0
    ):
        raise ValueError(f"hz must be finite and > 0, got {hz!r}")
    if isinstance(phase, bool) or not isinstance(phase, int) or phase not in (1, 2):
        raise ValueError(f"phase must be 1 or 2, got {phase!r}")

    period_s = 1.0 / float(hz)
    memory = ObstacleMemory(ObstacleMemoryConfig(odometry_shifting=False))
    navigator = AutonomousNavigator(
        NavigationConfig(avoidance_phase=phase, memory_enabled=False)
    )
    sender = RPiWifiSender(SenderConfig(pc_ip=pc_ip, port=port))
    cam = CameraInterface(target_hz=hz)

    try:
        cam.start()
        sender.connect()

        while True:
            goal_dict, raw_boundary = cam.get_latest()
            cam_goal_ts = _camera_timestamp(goal_dict)
            if cam_goal_ts is not None and cam_goal_ts > 0.0:
                break
            time.sleep(min(0.02, period_s))

        navigator.start()
        first_tick = True

        while True:
            if first_tick:
                first_tick = False
            else:
                goal_dict, raw_boundary = cam.get_latest()
                cam_goal_ts = _camera_timestamp(goal_dict)

            t_now = time.monotonic()

            goal_obs, camera_cloud = _camera_latest_to_contracts(
                goal_dict, raw_boundary
            )

            snapshot = memory.update(
                t_now=t_now,
                camera_points=camera_cloud,
            )

            nav_output = navigator.step(
                point_cloud=snapshot,
                odom_pose=None,
                goal_observation=goal_obs,
                timestamps={"camera": cam_goal_ts} if cam_goal_ts is not None else {},
                t_now=t_now,
            )
            nav_debug = navigator.get_debug_state()

            sender.send_point_cloud(
                snapshot,
                goal_detection=_goal_to_dict(goal_obs),
                nav_output=nav_output,
                nav_debug=nav_debug,
            )

            sleep_s = max(0.0, period_s - (time.monotonic() - t_now))
            if sleep_s > 0.0:
                time.sleep(sleep_s)
    except KeyboardInterrupt:
        pass
    finally:
        navigator.stop()
        cam.stop()
        sender.close()


def main(argv: Sequence[str] | None = None) -> None:
    try:
        args = parse_args(argv)
        run(pc_ip=args.pc_ip, port=args.port, hz=args.hz, phase=args.phase)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
