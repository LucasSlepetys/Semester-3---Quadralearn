"""
avoidance algorithm 1, no odometry:
python -m rpi.rpi_main --pc-ip <PC-IP>

avoidance algorithm 2, with odometry:
python -m rpi.rpi_main --pc-ip <PC-IP> --avoidance-phase 2 --odometry-shifting

manual teleop mode (UDP port 5006):
python -m rpi.rpi_main --pc-ip <PC-IP> --initial-mode teleop --teleop-port 5006
"""

from __future__ import annotations

import argparse
import math
import time
from collections.abc import Sequence
from typing import Any

try:
    from rpi.contracts import SystemState, TaskRequest
    from rpi.coordinator import (
        AutonomousSearchTask,
        BaseTask,
        ManualGoalTask,
        ManualTeleopTask,
        SensorSnapshot,
        SystemCoordinator,
    )
    from rpi.navigation import AutonomousNavigator, NavigationConfig
    from rpi.point_memory.obstacle_memory import ObstacleMemory, ObstacleMemoryConfig
    from rpi.rpi_pc_comm.rpi_teleop_receiver import (
        RPiTeleopReceiver,
        TeleopReceiverConfig,
    )
    from rpi.rpi_pc_comm.rpi_wifi_sender import RPiWifiSender, SenderConfig
except ImportError:
    from contracts import (  # pyright: ignore[reportMissingImports]
        SystemState,
        TaskRequest,
    )
    from coordinator import (  # pyright: ignore[reportMissingImports]
        AutonomousSearchTask,
        BaseTask,
        ManualGoalTask,
        ManualTeleopTask,
        SensorSnapshot,
        SystemCoordinator,
    )
    from navigation import (  # pyright: ignore[reportMissingImports]
        AutonomousNavigator,
        NavigationConfig,
    )
    from point_memory.obstacle_memory import (  # pyright: ignore[reportMissingImports]
        ObstacleMemory,
        ObstacleMemoryConfig,
    )
    from rpi_pc_comm.rpi_teleop_receiver import (  # pyright: ignore[reportMissingImports]
        RPiTeleopReceiver,
        TeleopReceiverConfig,
    )
    from rpi_pc_comm.rpi_wifi_sender import (  # pyright: ignore[reportMissingImports]
        RPiWifiSender,
        SenderConfig,
    )

_CameraInterface: Any
try:
    from rpi.sensor_interfaces.camera_interface import (
        CameraInterface as _CameraInterface,
    )
except ImportError:
    try:
        from sensor_interfaces.camera_interface import (  # pyright: ignore[reportMissingImports]
            CameraInterface as _CameraInterface,
        )
    except ImportError:
        _CameraInterface = None

CameraInterface: Any = _CameraInterface

__all__ = ["main", "parse_args", "run"]


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    """Parse command-line arguments for the RPi coordinator and telemetry loop."""
    parser = argparse.ArgumentParser(
        description="Run the RPi SystemCoordinator and stream telemetry over UDP."
    )
    parser.add_argument(
        "--pc-ip", type=str, required=True, help="Target PC IPv4 address."
    )
    parser.add_argument(
        "--port", type=int, default=5005, help="Target telemetry UDP port (default: 5005)."
    )
    parser.add_argument(
        "--teleop-port",
        type=int,
        default=5006,
        help="Local UDP port for PC-to-RPi manual teleop (default: 5006).",
    )
    parser.add_argument(
        "--hz", type=float, default=10.0, help="Loop frequency in Hz (default: 10.0)."
    )
    parser.add_argument(
        "--avoidance-phase",
        "--phase",
        dest="avoidance_phase",
        type=int,
        choices=(1, 2),
        default=1,
        help="Avoidance phase: 1 = Walk-Stop-Turn, 2 = VFH+ (default: 1).",
    )
    parser.add_argument(
        "--odometry-shifting",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="Enable odometry-shifted spatial memory (default: disabled).",
    )
    parser.add_argument(
        "--initial-mode",
        type=str,
        choices=("idle", "autonomous", "teleop"),
        default="autonomous",
        help="Initial coordinator mode at startup (default: autonomous).",
    )
    args = parser.parse_args(argv)
    args.pc_ip = args.pc_ip.strip()
    if not args.pc_ip:
        parser.error("--pc-ip must not be empty")
    if not (1 <= args.port <= 65535):
        parser.error("--port must be between 1 and 65535")
    if not (1 <= args.teleop_port <= 65535):
        parser.error("--teleop-port must be between 1 and 65535")
    if not math.isfinite(args.hz) or args.hz <= 0.0:
        parser.error("--hz must be finite and > 0")
    return args


def _initial_request_for_mode(initial_mode: str) -> TaskRequest | None:
    if initial_mode == "autonomous":
        return TaskRequest.start(SystemState.AUTONOMOUS_SEARCH)
    if initial_mode == "teleop":
        return TaskRequest.start(SystemState.MANUAL_TELEOP)
    if initial_mode == "idle":
        return None
    raise ValueError(f"Unsupported initial_mode: {initial_mode!r}")


def run(
    pc_ip: str,
    port: int = 5005,
    hz: float = 10.0,
    avoidance_phase: int = 1,
    odometry_shifting: bool = False,
    teleop_port: int = 5006,
    initial_mode: str = "autonomous",
) -> None:
    """Bootstrap hardware interfaces and run the timed SystemCoordinator loop."""
    if CameraInterface is None:
        raise RuntimeError(
            "CameraInterface could not be imported (picamera2 is required on Raspberry Pi)."
        )

    pc_ip = pc_ip.strip()
    period_s = 1.0 / float(hz)

    memory = ObstacleMemory(ObstacleMemoryConfig(odometry_shifting=odometry_shifting))
    navigator = AutonomousNavigator(
        NavigationConfig(
            avoidance_phase=avoidance_phase,
            odometry_shifting=odometry_shifting,
        )
    )
    sender = RPiWifiSender(SenderConfig(pc_ip=pc_ip, port=port))
    teleop_receiver = RPiTeleopReceiver(TeleopReceiverConfig(port=teleop_port))
    cam = CameraInterface(target_hz=hz)

    tasks: dict[SystemState, BaseTask] = {
        SystemState.AUTONOMOUS_SEARCH: AutonomousSearchTask(
            memory=memory, navigator=navigator
        ),
        SystemState.MANUAL_GOAL: ManualGoalTask(),
        SystemState.MANUAL_TELEOP: ManualTeleopTask(receiver=teleop_receiver),
    }
    coordinator = SystemCoordinator(tasks=tasks, telemetry_sender=sender)
    pending_request: TaskRequest | None = _initial_request_for_mode(initial_mode)

    try:
        cam.start()
        sender.connect()

        while True:
            goal_obs, camera_cloud = cam.get_latest()
            t_now = time.monotonic()
            sensors = SensorSnapshot(
                t_now=t_now,
                camera_cloud=camera_cloud,
                goal_obs=goal_obs,
            )

            coordinator.step(sensors, pending_request=pending_request)
            pending_request = None

            sleep_s = max(0.0, period_s - (time.monotonic() - t_now))
            if sleep_s > 0.0:
                time.sleep(sleep_s)
    except KeyboardInterrupt:
        pass
    finally:
        coordinator.shutdown()
        cam.stop()
        sender.close()


def main(argv: Sequence[str] | None = None) -> None:
    try:
        args = parse_args(argv)
        run(
            pc_ip=args.pc_ip,
            port=args.port,
            hz=args.hz,
            avoidance_phase=args.avoidance_phase,
            odometry_shifting=args.odometry_shifting,
            teleop_port=args.teleop_port,
            initial_mode=args.initial_mode,
        )
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
