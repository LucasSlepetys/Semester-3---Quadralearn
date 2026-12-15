"""
Run from QuadraLearn_RPi/:

stand mode (live IMU tilt stabilization + camera + PC visualizer, PWM stays OFF):
python -m hw_tests.test_05_sensor_fusion --port /dev/serial0 --pc-ip <PC-IP>

floor mode (adds prepare -> confirm_on_floor + odometry-shifted ObstacleMemory):
python -m hw_tests.test_05_sensor_fusion --port /dev/serial0 --pc-ip <PC-IP> --floor
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from collections.abc import Sequence

from .common import (
    TestReporter,
    add_luna_arg,
    add_serial_args,
    prompt_enter,
    prompt_enter_to_disable_pwm,
)


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Stage 5 HW test: full read-only sensor fusion (ESP32 IMU/Odom + "
            "CameraInterface + ObstacleMemory + PC Visualizer, no walking)."
        )
    )
    add_serial_args(parser)
    add_luna_arg(parser)
    parser.add_argument(
        "--pc-ip",
        type=str,
        default=None,
        help="Optional PC IPv4 address for live 2D visualizer telemetry.",
    )
    parser.add_argument(
        "--telemetry-port",
        type=int,
        default=5005,
        help="Target PC telemetry UDP port (default: 5005).",
    )
    parser.add_argument(
        "--hz",
        type=float,
        default=10.0,
        help="Fusion loop frequency in Hz (default: 10.0).",
    )
    parser.add_argument(
        "--floor",
        action="store_true",
        help="Run guided prepare -> confirm_on_floor to enable live odometry shifting.",
    )
    args = parser.parse_args(argv)
    if not math.isfinite(args.hz) or args.hz <= 0.0:
        parser.error("--hz must be finite and > 0")
    return args


def _send_packet(sender, packet) -> None:
    if hasattr(sender, "send_telemetry"):
        sender.send_telemetry(packet)
    else:
        sender.send(packet)


def _run(args: argparse.Namespace) -> int:
    from rpi.contracts import MotionCommand, NavState, PointTag, TelemetryPacket
    from rpi.esp32_comm.esp32_interface import Esp32Interface, Esp32InterfaceConfig
    from rpi.pc_comm.telemetry_sender import RPiWifiSender, SenderConfig
    from rpi.point_memory.point_cloud_memory import (
        ObstacleMemory,
        ObstacleMemoryConfig,
    )
    from rpi.sensors.camera_interface import CameraInterface

    rep = TestReporter(
        "Stage 5 — Full Sensor Fusion (ESP32 + Camera + Memory + PC Vis)"
    )
    esp = Esp32Interface.from_port(
        args.port,
        baud=args.baud,
        config=Esp32InterfaceConfig(enable_luna=args.enable_luna),
    )
    cam = CameraInterface(target_hz=args.hz, imu_provider=esp.get_tilt_rad)
    memory = ObstacleMemory(ObstacleMemoryConfig(odometry_shifting=args.floor))
    sender = (
        RPiWifiSender(SenderConfig(pc_ip=args.pc_ip.strip(), port=args.telemetry_port))
        if args.pc_ip
        else None
    )

    period_s = 1.0 / args.hz
    pwm_active = False
    luna_sweeping = False
    last_print = 0.0

    try:
        rep.section("1. Start ESP32, Camera & Optional WiFi Sender")
        esp.start()
        rep.check("Esp32Interface started", esp.is_healthy)

        if args.floor:
            prompt_enter("Support robot on stand with feet clear for prepare()")
            pwm_active = True
            ok, code = esp.request_prepare(wait=True, timeout_s=25.0)
            if not ok and code in (
                "NOT_CONNECTED",
                "LOCO_NOT_ALLOWED",
                "LOCO_ALREADY_DISABLED",
            ):
                pwm_active = False
            if not rep.check("prepare() completed", ok, f"code={code}"):
                return rep.summary()

            prompt_enter("Place robot flat on the floor for confirm_on_floor()")
            ok, code = esp.request_confirm_on_floor()
            if not rep.check("confirm_on_floor() accepted", ok, f"code={code}"):
                return rep.summary()

        cam.start(timeout_s=5.0)
        rep.check("CameraInterface started with live IMU tilt provider", True)

        if sender is not None:
            sender.connect()
            rep.check(
                "UDP telemetry sender connected",
                True,
                f"{args.pc_ip}:{args.telemetry_port}",
            )

        if args.enable_luna:
            ok, code = esp.request_luna_start_sweep()
            rep.check("luna/start_sweep accepted", ok, f"code={code}")
            luna_sweeping = ok

        rep.section("2. Live Fusion Loop (Ctrl+C to stop)")
        rep.info(
            "Verify on PC visualizer: tilting the robot keeps projected red-tape/ArUco "
            "floor coordinates steady"
            + ("; moving/rotating shifts stored memory points." if args.floor else ".")
        )

        while True:
            t_now = time.monotonic()
            goal_obs, cam_cloud = cam.get_latest()
            odom = esp.get_odom() if args.floor else None
            lidar_cloud = esp.take_lidar_cloud() if args.enable_luna else None
            active_cloud = memory.update(
                t_now=t_now,
                odom_pose=odom,
                camera_points=cam_cloud,
                lidar_points=lidar_cloud,
            )

            if sender is not None:
                pkt = TelemetryPacket(
                    point_cloud=active_cloud,
                    motion_command=MotionCommand(0.0, 0.0, t_now, source="hw_test_05"),
                    nav_state=NavState.INACTIVE,
                    goal=goal_obs,
                )
                _send_packet(sender, pkt)

            if t_now - last_print >= 1.0:
                last_print = t_now
                roll, pitch = esp.get_tilt_rad()
                odom_str = (
                    f"({odom.x:+.2f}, {odom.y:+.2f}, yaw={math.degrees(odom.yaw):+.1f} deg)"
                    if odom is not None
                    else "None"
                )
                goal_str = (
                    f"id={goal_obs.marker_id} ({goal_obs.x:+.2f}, {goal_obs.y:+.2f}) m"
                    if goal_obs.detected
                    else "none"
                )
                obs_str = (
                    f" | obs_pts={int((active_cloud.tags == PointTag.OBSTACLE).sum())}"
                    if args.enable_luna
                    else ""
                )
                rep.info(
                    f"healthy={esp.is_healthy} | tilt=({math.degrees(roll):+.1f}, "
                    f"{math.degrees(pitch):+.1f}) deg | odom={odom_str} | "
                    f"mem_pts={len(active_cloud)}{obs_str} | goal={goal_str}"
                )

            sleep_s = period_s - (time.monotonic() - t_now)
            if sleep_s > 0.0:
                time.sleep(sleep_s)

    except KeyboardInterrupt:
        rep.info("Fusion loop stopped by operator.")
        rep.check("Esp32Interface remained healthy during fusion run", esp.is_healthy)
    except Exception as exc:
        rep.check("Unhandled runtime exception", False, f"{type(exc).__name__}: {exc}")
    finally:
        cam.stop()
        if sender is not None:
            sender.close()
        if luna_sweeping and esp.is_healthy:
            try:
                ok_s, code_s = esp.request_luna_stop_sweep()
                rep.info(f"request_luna_stop_sweep -> accepted={ok_s}, code={code_s}")
            except (KeyboardInterrupt, Exception) as exc:
                rep.warn(f"request_luna_stop_sweep failed during teardown: {exc}")
        prompt_enter_to_disable_pwm(esp, rep, pwm_active=pwm_active)
        esp.stop()
        rep.info("All interfaces stopped cleanly.")

    return rep.summary()


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    return _run(args)


if __name__ == "__main__":
    sys.exit(main())
