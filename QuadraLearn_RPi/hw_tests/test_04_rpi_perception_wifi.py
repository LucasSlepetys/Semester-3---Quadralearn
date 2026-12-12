"""
Run from QuadraLearn_RPi/ (RPi-only, no ESP32 required):

terminal-only camera + obstacle memory check:
python -m hw_tests.test_04_rpi_perception_wifi

with live 2D PC visualizer (run `python -m pc.main` on PC first):
python -m hw_tests.test_04_rpi_perception_wifi --pc-ip <PC-IP> --telemetry-port 5005

timed run (auto-exits after 10 s):
python -m hw_tests.test_04_rpi_perception_wifi --pc-ip <PC-IP> --duration-s 10
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from collections.abc import Sequence

from .common import TestReporter


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Stage 4 HW test (RPi-only, no ESP32): verify CameraInterface, "
            "ObstacleMemory, and optional UDP telemetry to QuadraLearn_PC."
        )
    )
    parser.add_argument(
        "--pc-ip",
        type=str,
        default=None,
        help="Optional PC IPv4 address to stream UDP telemetry to (omit for terminal-only).",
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
        default=8.0,
        help="Camera & loop frequency in Hz (default: 8.0).",
    )
    parser.add_argument(
        "--duration-s",
        type=float,
        default=0.0,
        help="Run duration in seconds (0 = run until Ctrl+C; default: 0).",
    )
    args = parser.parse_args(argv)
    if not math.isfinite(args.hz) or args.hz <= 0.0:
        parser.error("--hz must be finite and > 0")
    if not math.isfinite(args.duration_s) or args.duration_s < 0.0:
        parser.error("--duration-s must be finite and >= 0")
    return args


def _send_packet(sender, packet) -> None:
    if hasattr(sender, "send_telemetry"):
        sender.send_telemetry(packet)
    else:
        sender.send(packet)


def _run(args: argparse.Namespace) -> int:
    from rpi.contracts import MotionCommand, NavState, TelemetryPacket
    from rpi.pc_comm.telemetry_sender import RPiWifiSender, SenderConfig
    from rpi.point_memory.point_cloud_memory import (
        ObstacleMemory,
        ObstacleMemoryConfig,
    )
    from rpi.sensors.camera_interface import CameraInterface

    rep = TestReporter("Stage 4 — RPi Perception (Camera + Memory) & PC WiFi Telemetry")
    cam = CameraInterface(target_hz=args.hz)
    memory = ObstacleMemory(ObstacleMemoryConfig(odometry_shifting=False))
    sender = (
        RPiWifiSender(SenderConfig(pc_ip=args.pc_ip.strip(), port=args.telemetry_port))
        if args.pc_ip
        else None
    )

    period_s = 1.0 / args.hz
    frames_seen = 0
    last_cam_ts = -1.0
    last_print = 0.0
    t_start = time.monotonic()

    try:
        rep.section("1. Start CameraInterface & Optional WiFi Sender")
        cam.start(timeout_s=5.0)
        rep.check("PiCamera2 started and produced first frame", True)

        if sender is not None:
            sender.connect()
            rep.check(
                "UDP telemetry sender connected",
                True,
                f"{args.pc_ip}:{args.telemetry_port}",
            )
            rep.info("Start `python -m pc.main` on your PC to view live 2D points.")

        rep.section("2. Live Perception Loop (Ctrl+C to stop)")
        while True:
            t_now = time.monotonic()
            if args.duration_s > 0.0 and (t_now - t_start) >= args.duration_s:
                break

            goal_obs, cam_cloud = cam.get_latest()
            if cam_cloud.timestamp > last_cam_ts:
                frames_seen += 1
                last_cam_ts = cam_cloud.timestamp

            active_cloud = memory.update(t_now=t_now, camera_points=cam_cloud)

            if sender is not None:
                pkt = TelemetryPacket(
                    point_cloud=active_cloud,
                    motion_command=MotionCommand(0.0, 0.0, t_now, source="hw_test_04"),
                    nav_state=NavState.INACTIVE,
                    goal=goal_obs,
                )
                _send_packet(sender, pkt)

            if t_now - last_print >= 1.0:
                last_print = t_now
                goal_str = (
                    f"DETECTED id={goal_obs.marker_id} ({goal_obs.x:+.2f}, {goal_obs.y:+.2f}) m"
                    if goal_obs.detected
                    else "none"
                )
                rep.info(
                    f"frames={frames_seen} | cam_pts={len(cam_cloud)} | "
                    f"mem_pts={len(active_cloud)} | goal={goal_str}"
                )

            sleep_s = period_s - (time.monotonic() - t_now)
            if sleep_s > 0.0:
                time.sleep(sleep_s)

        rep.check(
            "Captured multiple camera frames cleanly",
            frames_seen >= 2,
            f"frames_seen={frames_seen}",
        )

    except KeyboardInterrupt:
        rep.info(f"Stopped by operator after {frames_seen} frames.")
        rep.check(
            "Captured camera frames before stop",
            frames_seen >= 1,
            f"frames={frames_seen}",
        )
    except Exception as exc:
        rep.check("Unhandled runtime exception", False, f"{type(exc).__name__}: {exc}")
    finally:
        cam.stop()
        if sender is not None:
            sender.close()
        rep.info("Camera and WiFi sender closed.")

    return rep.summary()


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    return _run(args)


if __name__ == "__main__":
    sys.exit(main())
