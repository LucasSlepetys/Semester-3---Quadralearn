"""
Run from QuadraLearn_RPi/:

1) Dry-run in arena first (camera + memory + navigator + PC visualizer, NO walking):
python -m hw_tests.test_09_autonomous_search_task --port /dev/serial0 --pc-ip <PC-IP> --dry-run

2) Full autonomous search (Phase 1 Walk-Stop-Turn, odometry shifting ON, live PC visualizer):
python -m hw_tests.test_09_autonomous_search_task --port /dev/serial0 --pc-ip <PC-IP> --avoidance-phase 1

3) Full autonomous search (Phase 2 VFH+):
python -m hw_tests.test_09_autonomous_search_task --port /dev/serial0 --pc-ip <PC-IP> --avoidance-phase 2
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from collections.abc import Sequence

from .common import TestReporter, add_serial_args, prompt_enter


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Stage 9 HW test: full AutonomousSearchTask integration test "
            "(Camera + ObstacleMemory + AutonomousNavigator + ESP32 + PC Visualizer)."
        )
    )
    add_serial_args(parser)
    parser.add_argument(
        "--pc-ip",
        type=str,
        default=None,
        help="Optional PC IPv4 address for live 2D visualizer telemetry (recommended).",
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
        help="Coordinator loop frequency in Hz (default: 10.0).",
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
        default=True,
        help="Enable odometry-shifted ObstacleMemory (default: enabled).",
    )
    parser.add_argument(
        "--timeout-s",
        type=float,
        default=240.0,
        help="Safety timeout in seconds (0 = unlimited; default: 240.0).",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Run full perception & navigation pipeline WITHOUT enabling ESP32 walking.",
    )
    args = parser.parse_args(argv)
    if not (1 <= args.telemetry_port <= 65535):
        parser.error("--telemetry-port must be between 1 and 65535")
    if not math.isfinite(args.hz) or args.hz <= 0.0:
        parser.error("--hz must be finite and > 0")
    if not math.isfinite(args.timeout_s) or args.timeout_s < 0.0:
        parser.error("--timeout-s must be finite and >= 0")
    return args


def _run(args: argparse.Namespace) -> int:
    from rpi.contracts import SystemEvent, SystemState, TaskRequest
    from rpi.coordinator import (
        AutonomousSearchTask,
        SensorSnapshot,
        SystemCoordinator,
    )
    from rpi.esp32_comm.esp32_interface import Esp32Interface
    from rpi.navigation import AutonomousNavigator, NavigationConfig
    from rpi.pc_comm.telemetry_sender import RPiWifiSender, SenderConfig
    from rpi.point_memory.point_cloud_memory import (
        ObstacleMemory,
        ObstacleMemoryConfig,
    )
    from rpi.sensors.camera_interface import CameraInterface

    rep = TestReporter(
        f"Stage 9 — AutonomousSearchTask (Phase {args.avoidance_phase})"
        + (" [DRY-RUN]" if args.dry_run else "")
    )
    rep.warn(
        "TF-Luna LiDAR is not enabled yet: red-tape boundaries & ArUco goals are "
        "active, but physical obstacles are NOT detected. Keep the arena clear of "
        "un-taped physical obstacles and stay ready to Ctrl+C."
    )

    esp = Esp32Interface.from_port(args.port, baud=args.baud)
    cam = CameraInterface(target_hz=args.hz, imu_provider=esp.get_tilt_rad)
    memory = ObstacleMemory(
        ObstacleMemoryConfig(odometry_shifting=args.odometry_shifting)
    )
    navigator = AutonomousNavigator(
        NavigationConfig(
            avoidance_phase=args.avoidance_phase,
            odometry_shifting=args.odometry_shifting,
        )
    )
    sender = (
        RPiWifiSender(SenderConfig(pc_ip=args.pc_ip.strip(), port=args.telemetry_port))
        if args.pc_ip
        else None
    )
    coordinator = SystemCoordinator(
        tasks={
            SystemState.AUTONOMOUS_SEARCH: AutonomousSearchTask(
                memory=memory, navigator=navigator
            )
        },
        telemetry_sender=sender,
        locomotion_sink=None if args.dry_run else esp.send_motion_command,
    )

    period_s = 1.0 / args.hz
    pwm_active = False
    walking_active = False
    cam_started = False

    try:
        rep.section("1. Start ESP32, Camera & Optional WiFi Telemetry")
        esp.start()
        rep.check("Esp32Interface started & healthy", esp.is_healthy)

        if not args.dry_run or args.odometry_shifting:
            prompt_enter("Support robot on stand (feet clear) for prepare()")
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

            prompt_enter(
                "Place robot inside the red-taped arena with ArUco goal marker placed."
            )
            ok, code = esp.request_confirm_on_floor()
            if not rep.check("confirm_on_floor() accepted", ok, f"code={code}"):
                return rep.summary()

            ok, code = esp.request_odometry_reset()
            rep.check("odometry/reset accepted", ok, f"code={code}")

        cam.start(timeout_s=5.0)
        cam_started = True
        rep.check("CameraInterface started with live IMU tilt provider", True)

        if sender is not None:
            sender.connect()
            rep.check(
                "UDP telemetry sender connected",
                True,
                f"{args.pc_ip}:{args.telemetry_port}",
            )
            rep.info("Open `python -m pc.main` on your PC to monitor search live.")

        if not args.dry_run:
            ok, code = esp.request_set_motion(0.0, 0.0)
            if not rep.check("Initial set_motion(0, 0) accepted", ok, f"code={code}"):
                return rep.summary()
            ok, code = esp.request_start()
            if not rep.check("locomotion/start accepted", ok, f"code={code}"):
                return rep.summary()
            walking_active = True

        rep.section("2. Live Autonomous Search Loop (Ctrl+C to stop)")
        pending: TaskRequest | None = TaskRequest.start(SystemState.AUTONOMOUS_SEARCH)
        t_start = time.monotonic()
        last_print = 0.0
        prev_nav_state = None
        seen_goal = False

        while True:
            t_now = time.monotonic()
            if args.timeout_s > 0.0 and (t_now - t_start) >= args.timeout_s:
                rep.check(
                    f"Autonomous search finished within {args.timeout_s:.0f}s",
                    False,
                    f"timed out (seen_goal={seen_goal}, last_nav_state={prev_nav_state})",
                )
                break

            goal_obs, camera_cloud = cam.get_latest()
            odom = esp.get_odom() if args.odometry_shifting else None
            if goal_obs.detected:
                seen_goal = True

            sensors = SensorSnapshot(
                t_now=t_now,
                camera_cloud=camera_cloud,
                goal_obs=goal_obs,
                lidar_cloud=esp.get_lidar_cloud(),
                odom_pose=odom,
            )
            cmd, status = coordinator.step(sensors, pending_request=pending)
            pending = None

            st_pair = esp.get_locomotion_status()
            esp_state = (
                str(st_pair[0].get("state", "UNKNOWN")) if st_pair else "UNKNOWN"
            )
            if not esp.is_healthy:
                rep.check(
                    "ESP32 link remained healthy", False, f"last_error={esp.last_error}"
                )
                break
            if esp_state in ("STATE_FAULT_HOLD", "STATE_FAULT_STOPPING"):
                rep.check("ESP32 remained fault-free", False, f"esp_state={esp_state}")
                break

            state_changed = status.nav_state != prev_nav_state
            prev_nav_state = status.nav_state
            if state_changed or (t_now - last_print >= 1.0):
                last_print = t_now
                nav_name = status.nav_state.value if status.nav_state else "NONE"
                goal_str = (
                    f"id={goal_obs.marker_id} ({goal_obs.x:+.2f}, {goal_obs.y:+.2f})m"
                    if goal_obs.detected
                    else "none"
                )
                odom_str = (
                    f"({odom.x:+.2f}, {odom.y:+.2f}, {math.degrees(odom.yaw):+.0f}deg)"
                    if odom is not None
                    else "None"
                )
                rep.info(
                    f"t={t_now - t_start:5.1f}s | nav={nav_name:<12} | "
                    f"cmd=({cmd.forward_m_s:+.3f}, {cmd.turn_rad_s:+.3f}) | "
                    f"cam_pts={len(camera_cloud):3d} | goal={goal_str} | "
                    f"odom={odom_str} | esp={esp_state}"
                )

            if status.event == SystemEvent.COMPLETED:
                rep.check(
                    "AutonomousSearchTask reached ArUco GOAL_REACHED",
                    True,
                    f"elapsed={t_now - t_start:.1f}s, msg={status.message!r}",
                )
                break
            if status.event == SystemEvent.FAULT:
                rep.check(
                    "AutonomousSearchTask ran without FAULT",
                    False,
                    status.message,
                )
                break

            sleep_s = period_s - (time.monotonic() - t_now)
            if sleep_s > 0.0:
                time.sleep(sleep_s)

    except KeyboardInterrupt:
        rep.info("Autonomous search stopped by operator (Ctrl+C).")
    except Exception as exc:
        rep.check("Unhandled runtime exception", False, f"{type(exc).__name__}: {exc}")
    finally:
        coordinator.shutdown()
        if walking_active:
            try:
                ok, code = esp.request_stop(wait=True, timeout_s=15.0)
                rep.info(f"request_stop -> accepted={ok}, code={code}")
            except KeyboardInterrupt:
                rep.warn("Second Ctrl+C during request_stop; continuing teardown.")
            except Exception as exc:
                rep.warn(f"request_stop failed during teardown: {exc}")
        if cam_started:
            try:
                cam.stop()
            except (Exception, KeyboardInterrupt) as exc:
                rep.warn(f"cam.stop() failed/interrupted during teardown: {exc!r}")
        if sender is not None:
            sender.close()
        if pwm_active:
            if sys.stdin.isatty():
                try:
                    prompt_enter("Support robot before disabling servo PWM")
                    ok, code = esp.request_disable_pwm()
                    rep.info(f"request_disable_pwm -> accepted={ok}, code={code}")
                except KeyboardInterrupt:
                    rep.warn("Second Ctrl+C; closing without disable_pwm.")
                except Exception as exc:
                    rep.warn(f"request_disable_pwm failed during teardown: {exc}")
            else:
                try:
                    ok, code = esp.request_disable_pwm()
                    rep.info(f"request_disable_pwm -> accepted={ok}, code={code}")
                except KeyboardInterrupt:
                    rep.warn("Second Ctrl+C; closing without disable_pwm.")
                except Exception as exc:
                    rep.warn(f"request_disable_pwm failed during teardown: {exc}")
        esp.stop()
        rep.info("All interfaces stopped cleanly.")

    return rep.summary()


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    return _run(args)


if __name__ == "__main__":
    sys.exit(main())
