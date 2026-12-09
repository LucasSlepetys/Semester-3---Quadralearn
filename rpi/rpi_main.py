"""
avoidance algorithm 1, no odometry:
python -m rpi.rpi_main --pc-ip <PC-IP>

avoidance algorithm 2, with odometry:
python -m rpi.rpi_main --pc-ip <PC-IP> --avoidance-phase 2 --odometry-shifting
"""

from __future__ import annotations

import argparse
import math
import time
from collections.abc import Sequence

try:
    from rpi.contracts import NavState, TelemetryPacket
    from rpi.point_memory.obstacle_memory import ObstacleMemory, ObstacleMemoryConfig
    from rpi.rpi_pc_comm.rpi_wifi_sender import RPiWifiSender, SenderConfig
    from rpi.search_algorithm import AutonomousNavigator, NavigationConfig
    from rpi.sensor_interfaces.camera_interface import CameraInterface
except ImportError:
    from contracts import (  # pyright: ignore[reportMissingImports]
        NavState,
        TelemetryPacket,
    )
    from point_memory.obstacle_memory import (  # pyright: ignore[reportMissingImports]
        ObstacleMemory,
        ObstacleMemoryConfig,
    )
    from rpi_pc_comm.rpi_wifi_sender import (  # pyright: ignore[reportMissingImports]
        RPiWifiSender,
        SenderConfig,
    )
    from search_algorithm import (  # pyright: ignore[reportMissingImports]
        AutonomousNavigator,
        NavigationConfig,
    )
    from sensor_interfaces.camera_interface import (  # pyright: ignore[reportMissingImports]
        CameraInterface,
    )


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    """Parse command-line arguments for the RPi UDP streaming loop."""
    parser = argparse.ArgumentParser(
        description="Update ObstacleMemory on the RPi and stream telemetry over UDP."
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
    avoidance_phase: int = 1,
    odometry_shifting: bool = False,
) -> None:
    """Run the ObstacleMemory, AutonomousNavigator, and WiFi streaming loop."""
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
    cam = CameraInterface(target_hz=hz)

    try:
        cam.start()
        sender.connect()
        navigator.start()

        while True:
            goal_obs, camera_cloud = cam.get_latest()
            t_now = time.monotonic()

            snapshot = memory.update(
                t_now=t_now,
                camera_points=camera_cloud,
            )

            cmd = navigator.step(
                point_cloud=snapshot,
                odom_pose=None,
                goal_observation=goal_obs,
                timestamps={"camera": goal_obs.timestamp},
                t_now=t_now,
            )

            sender.send(
                TelemetryPacket(
                    point_cloud=snapshot,
                    motion_command=cmd,
                    nav_state=NavState(navigator.state.value),
                    goal=goal_obs,
                )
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
        run(
            pc_ip=args.pc_ip,
            port=args.port,
            hz=args.hz,
            avoidance_phase=args.avoidance_phase,
            odometry_shifting=args.odometry_shifting,
        )
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
