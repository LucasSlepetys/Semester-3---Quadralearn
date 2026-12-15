"""
no telemetry, no teleop, no odometry:
python -m rpi.main --initial-mode idle

avoidance algorithm 1 with telemetry:
python -m rpi.main --pc-ip <PC-IP> --telemetry-port 5005

avoidance algorithm 1 with ESP32 odometry/IMU and telemetry:
python -m rpi.main --pc-ip <PC-IP> --telemetry-port 5005 --esp32-port /dev/serial0 --avoidance-phase 1 --odometry-shifting

avoidance algorithm 1 with ESP32 odometry/IMU, TF-Luna LiDAR, and telemetry:
python -m rpi.main --pc-ip <PC-IP> --telemetry-port 5005 --esp32-port /dev/serial0 --enable-luna --initial-mode autonomous --odometry-shifting

avoidance algorithm 1 with teleop with telemetry:
python -m rpi.main --pc-ip <PC-IP> --telemetry-port 5005 --initial-mode teleop --teleop-port 5006
"""

from __future__ import annotations

import argparse
import logging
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
    from rpi.esp32_comm.esp32_interface import Esp32Interface, Esp32InterfaceConfig
    from rpi.navigation import AutonomousNavigator, NavigationConfig
    from rpi.pc_comm.telemetry_sender import RPiWifiSender, SenderConfig
    from rpi.pc_comm.teleop_receiver import RPiTeleopReceiver, TeleopReceiverConfig
    from rpi.point_memory.point_cloud_memory import (
        ObstacleMemory,
        ObstacleMemoryConfig,
    )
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
    from esp32_comm.esp32_interface import (  # pyright: ignore[reportMissingImports]
        Esp32Interface,
        Esp32InterfaceConfig,
    )
    from navigation import (  # pyright: ignore[reportMissingImports]
        AutonomousNavigator,
        NavigationConfig,
    )
    from pc_comm.telemetry_sender import (  # pyright: ignore[reportMissingImports]
        RPiWifiSender,
        SenderConfig,
    )
    from pc_comm.teleop_receiver import (  # pyright: ignore[reportMissingImports]
        RPiTeleopReceiver,
        TeleopReceiverConfig,
    )
    from point_memory.point_cloud_memory import (  # pyright: ignore[reportMissingImports]
        ObstacleMemory,
        ObstacleMemoryConfig,
    )

_CameraInterface: Any
try:
    from rpi.sensors.camera_interface import CameraInterface as _CameraInterface
except ImportError:
    try:
        from sensors.camera_interface import (  # pyright: ignore[reportMissingImports]
            CameraInterface as _CameraInterface,
        )
    except ImportError:
        _CameraInterface = None

CameraInterface: Any = _CameraInterface
_LOGGER = logging.getLogger(__name__)

__all__ = ["main", "parse_args", "run"]


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    """Parse command-line arguments for the RPi coordinator and telemetry loop."""
    parser = argparse.ArgumentParser(
        description="Run the RPi SystemCoordinator and optional UDP telemetry/teleop."
    )
    parser.add_argument(
        "--pc-ip",
        type=str,
        default=None,
        help="Target PC IPv4 address for telemetry (omit to disable telemetry).",
    )
    parser.add_argument(
        "--telemetry-port",
        type=int,
        default=None,
        help="Target telemetry UDP port (requires --pc-ip; defaults to 5005 if only --pc-ip is given).",
    )
    parser.add_argument(
        "--teleop-port",
        type=int,
        nargs="?",
        const=5006,
        default=None,
        help="Enable PC-to-RPi teleop on this local UDP port (default 5006 if flag is given without a number; omit to disable).",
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
        default="idle",
        help="Initial coordinator mode at startup.",
    )
    parser.add_argument(
        "--esp32-port",
        type=str,
        nargs="?",
        const="/dev/serial0",
        default=None,
        help=(
            "Enable ESP32 GPIO UART serial port (default: /dev/serial0 if flag is "
            "given without a value; alternatives: /dev/ttyAMA0 or /dev/ttyUSB0 "
            "for USB-to-UART; omit to disable)."
        ),
    )
    parser.add_argument(
        "--enable-luna",
        action=argparse.BooleanOptionalAction,
        default=False,
        help=(
            "Enable TF-Luna LiDAR polling and autonomous pan-sweep control "
            "(requires --esp32-port; default: disabled)."
        ),
    )
    args = parser.parse_args(argv)

    if args.pc_ip is not None:
        args.pc_ip = args.pc_ip.strip()
        if not args.pc_ip:
            parser.error("--pc-ip must not be empty")
    if args.esp32_port is not None:
        args.esp32_port = args.esp32_port.strip()
        if not args.esp32_port:
            parser.error("--esp32-port must not be empty")
    if args.enable_luna and args.esp32_port is None:
        parser.error("--enable-luna requires --esp32-port")
    if args.telemetry_port is not None and args.pc_ip is None:
        parser.error("--telemetry-port requires --pc-ip")
    if args.pc_ip is not None and args.telemetry_port is None:
        args.telemetry_port = 5005
    if args.telemetry_port is not None and not (1 <= args.telemetry_port <= 65535):
        parser.error("--telemetry-port must be between 1 and 65535")
    if args.teleop_port is not None and not (1 <= args.teleop_port <= 65535):
        parser.error("--teleop-port must be between 1 and 65535")
    if not math.isfinite(args.hz) or args.hz <= 0.0:
        parser.error("--hz must be finite and > 0")
    if args.teleop_port is None and args.initial_mode == "teleop":
        parser.error("--initial-mode teleop requires --teleop-port")
    return args


def _initial_request_for_mode(initial_mode: str) -> TaskRequest | None:
    if initial_mode == "autonomous":
        return TaskRequest.start(SystemState.AUTONOMOUS_SEARCH)
    if initial_mode == "teleop":
        return TaskRequest.start(SystemState.MANUAL_TELEOP)
    if initial_mode == "idle":
        return None
    raise ValueError(f"Unsupported initial_mode: {initial_mode!r}")


def _sync_luna_sweep_state(
    esp32: Esp32Interface | None,
    enable_luna: bool,
    prev_state: SystemState,
    curr_state: SystemState,
) -> None:
    """Start or stop ESP32 TF-Luna pan sweeping on AUTONOMOUS_SEARCH transitions."""
    if esp32 is None or not enable_luna or prev_state == curr_state:
        return
    if curr_state == SystemState.AUTONOMOUS_SEARCH:
        accepted, code = esp32.request_luna_start_sweep()
        if not accepted:
            _LOGGER.warning("Failed to start TF-Luna sweep: %s", code)
    elif prev_state == SystemState.AUTONOMOUS_SEARCH:
        accepted, code = esp32.request_luna_stop_sweep()
        if not accepted:
            _LOGGER.warning("Failed to stop TF-Luna sweep: %s", code)


def run(
    pc_ip: str | None = None,
    telemetry_port: int | None = None,
    hz: float = 10.0,
    avoidance_phase: int = 1,
    odometry_shifting: bool = False,
    teleop_port: int | None = None,
    initial_mode: str = "autonomous",
    esp32_port: str | None = None,
    enable_luna: bool = False,
) -> None:
    """Bootstrap hardware interfaces and run the timed SystemCoordinator loop."""
    if CameraInterface is None:
        raise RuntimeError(
            "CameraInterface could not be imported (picamera2 is required on Raspberry Pi)."
        )

    pc_ip = pc_ip.strip() if pc_ip is not None else None
    esp32_port = esp32_port.strip() if esp32_port is not None else None
    if enable_luna and not esp32_port:
        raise ValueError("enable_luna=True requires a non-empty esp32_port")
    period_s = 1.0 / float(hz)

    memory = ObstacleMemory(ObstacleMemoryConfig(odometry_shifting=odometry_shifting))
    navigator = AutonomousNavigator(
        NavigationConfig(
            avoidance_phase=avoidance_phase,
            odometry_shifting=odometry_shifting,
        )
    )
    sender: RPiWifiSender | None = (
        RPiWifiSender(SenderConfig(pc_ip=pc_ip, port=telemetry_port))
        if pc_ip is not None and telemetry_port is not None
        else None
    )
    esp32: Esp32Interface | None = (
        Esp32Interface.from_port(
            esp32_port, config=Esp32InterfaceConfig(enable_luna=enable_luna)
        )
        if esp32_port is not None
        else None
    )
    cam = CameraInterface(
        target_hz=hz,
        imu_provider=esp32.get_tilt_rad if esp32 is not None else None,
    )

    tasks: dict[SystemState, BaseTask] = {
        SystemState.AUTONOMOUS_SEARCH: AutonomousSearchTask(
            memory=memory, navigator=navigator
        ),
        SystemState.MANUAL_GOAL: ManualGoalTask(),
    }
    if teleop_port is not None:
        teleop_receiver = RPiTeleopReceiver(TeleopReceiverConfig(port=teleop_port))
        tasks[SystemState.MANUAL_TELEOP] = ManualTeleopTask(receiver=teleop_receiver)

    coordinator = SystemCoordinator(tasks=tasks, telemetry_sender=sender)
    pending_request: TaskRequest | None = _initial_request_for_mode(initial_mode)
    prev_state: SystemState = SystemState.IDLE

    try:
        if esp32 is not None:
            esp32.start()
        cam.start()
        if sender is not None:
            sender.connect()

        while True:
            goal_obs, camera_cloud = cam.get_latest()
            t_now = time.monotonic()
            sensors = SensorSnapshot(
                t_now=t_now,
                camera_cloud=camera_cloud,
                goal_obs=goal_obs,
                lidar_cloud=esp32.take_lidar_cloud() if esp32 is not None else None,
                odom_pose=esp32.get_odom() if esp32 is not None else None,
            )

            coordinator.step(sensors, pending_request=pending_request)
            pending_request = None
            curr_state = coordinator.state
            _sync_luna_sweep_state(esp32, enable_luna, prev_state, curr_state)
            prev_state = curr_state

            sleep_s = max(0.0, period_s - (time.monotonic() - t_now))
            if sleep_s > 0.0:
                time.sleep(sleep_s)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            coordinator.shutdown()
        except Exception:
            _LOGGER.warning("Exception during coordinator shutdown", exc_info=True)
        try:
            cam.stop()
        except Exception:
            _LOGGER.warning("Exception while stopping camera", exc_info=True)
        try:
            if esp32 is not None:
                try:
                    if enable_luna and esp32.is_healthy:
                        try:
                            accepted, code = esp32.request_luna_stop_sweep()
                            if not accepted:
                                _LOGGER.warning(
                                    "Failed to stop TF-Luna sweep during shutdown: %s",
                                    code,
                                )
                        except Exception:
                            _LOGGER.warning(
                                "Exception while stopping TF-Luna sweep during shutdown",
                                exc_info=True,
                            )
                finally:
                    try:
                        esp32.stop()
                    except Exception:
                        _LOGGER.warning(
                            "Exception while stopping ESP32 interface",
                            exc_info=True,
                        )
        finally:
            if sender is not None:
                try:
                    sender.close()
                except Exception:
                    _LOGGER.warning(
                        "Exception while closing telemetry sender",
                        exc_info=True,
                    )


def main(argv: Sequence[str] | None = None) -> None:
    try:
        args = parse_args(argv)
        run(
            pc_ip=args.pc_ip,
            telemetry_port=args.telemetry_port,
            hz=args.hz,
            avoidance_phase=args.avoidance_phase,
            odometry_shifting=args.odometry_shifting,
            teleop_port=args.teleop_port,
            initial_mode=args.initial_mode,
            esp32_port=args.esp32_port,
            enable_luna=args.enable_luna,
        )
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
