"""
Run from QuadraLearn_RPi/:

1) Closed-loop forward goal (0.15 m using ESP32 odometry, ~10 s at 0.015 m/s):
python -m hw_tests.test_08_manual_goal_task --port /dev/serial0 --distance 0.15

2) Closed-loop 90-degree CCW left turn (~26 s at 0.060 rad/s):
python -m hw_tests.test_08_manual_goal_task --port /dev/serial0 --distance 0.0 --angle-deg 90

3) Open-loop timed walk (0.15 m without odometry feedback):
python -m hw_tests.test_08_manual_goal_task --port /dev/serial0 --distance 0.15 --open-loop

4) Dry-run (verify ManualGoalTask transitions without walking):
python -m hw_tests.test_08_manual_goal_task --port /dev/serial0 --distance 0.15 --open-loop --dry-run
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
            "Stage 8 HW test: verify ManualGoalTask closed-loop (odometry) or "
            "open-loop distance/turn execution through SystemCoordinator."
        )
    )
    add_serial_args(parser)
    parser.add_argument(
        "--distance",
        type=float,
        default=0.15,
        help="Target signed forward distance in meters (default: 0.15).",
    )
    parser.add_argument(
        "--angle-deg",
        type=float,
        default=0.0,
        help="Target signed turn angle in degrees (+CCW left, -CW right; default: 0.0).",
    )
    parser.add_argument(
        "--speed",
        type=float,
        default=0.015,
        help="Commanded linear speed magnitude in m/s (default: 0.015).",
    )
    parser.add_argument(
        "--turn-rate",
        type=float,
        default=0.060,
        help="Commanded yaw speed magnitude in rad/s (default: 0.060).",
    )
    parser.add_argument(
        "--open-loop",
        action="store_true",
        help="Run timed open-loop instead of closed-loop ESP32 odometry.",
    )
    parser.add_argument(
        "--timeout-s",
        type=float,
        default=45.0,
        help="Safety timeout in seconds (default: 45.0).",
    )
    parser.add_argument(
        "--hz",
        type=float,
        default=10.0,
        help="Coordinator loop frequency in Hz (default: 10.0).",
    )
    parser.add_argument(
        "--pc-ip",
        type=str,
        default=None,
        help="Optional PC IPv4 address for UDP telemetry streaming.",
    )
    parser.add_argument(
        "--telemetry-port",
        type=int,
        default=5005,
        help="Target PC telemetry UDP port (default: 5005).",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Run coordinator without calling ESP32 start() or sending motion.",
    )
    args = parser.parse_args(argv)
    for name in ("distance", "angle_deg", "speed", "turn_rate", "timeout_s", "hz"):
        if not math.isfinite(getattr(args, name)):
            parser.error(f"--{name.replace('_', '-')} must be finite")
    if (
        args.speed <= 0.0
        or args.turn_rate <= 0.0
        or args.timeout_s <= 0.0
        or args.hz <= 0.0
    ):
        parser.error("--speed, --turn-rate, --timeout-s, and --hz must be > 0")
    if args.distance == 0.0 and args.angle_deg == 0.0:
        parser.error("Provide a non-zero --distance and/or --angle-deg")
    return args


def _wait_for_odom(esp, timeout_s: float = 2.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        odom = esp.get_odom()
        if odom is not None:
            return odom
        time.sleep(0.02)
    return None


def _run(args: argparse.Namespace) -> int:
    from rpi.contracts import (
        GoalObservation,
        PointCloud,
        SystemEvent,
        SystemState,
        TaskRequest,
    )
    from rpi.coordinator import (
        ManualGoalConfig,
        ManualGoalTask,
        SensorSnapshot,
        SystemCoordinator,
    )
    from rpi.esp32_comm.esp32_interface import Esp32Interface
    from rpi.pc_comm.telemetry_sender import RPiWifiSender, SenderConfig

    use_odom = not args.open_loop
    angle_rad = math.radians(args.angle_deg)
    mode_tag = "CLOSED-LOOP ODOM" if use_odom else "OPEN-LOOP TIMED"

    rep = TestReporter(
        f"Stage 8 — ManualGoalTask ({mode_tag})"
        + (" [DRY-RUN]" if args.dry_run else "")
    )
    esp = Esp32Interface.from_port(args.port, baud=args.baud)
    goal_task = ManualGoalTask(
        config=ManualGoalConfig(
            default_speed_m_s=args.speed,
            default_turn_rad_s=args.turn_rate,
        )
    )
    sender = (
        RPiWifiSender(SenderConfig(pc_ip=args.pc_ip.strip(), port=args.telemetry_port))
        if args.pc_ip
        else None
    )
    coordinator = SystemCoordinator(
        tasks={SystemState.MANUAL_GOAL: goal_task},
        telemetry_sender=sender,
        locomotion_sink=None if args.dry_run else esp.send_motion_command,
    )

    period_s = 1.0 / args.hz
    pwm_active = False
    walking_active = False

    try:
        rep.section("1. Connect, Prepare & Reset Odometry")
        esp.start()
        rep.check("Esp32Interface started & healthy", esp.is_healthy)

        if not args.dry_run or use_odom:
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
                "Place robot flat on the floor with CLEAR SPACE ahead.\n"
                "    WARNING: ManualGoalTask ignores obstacles!"
            )
            ok, code = esp.request_confirm_on_floor()
            if not rep.check("confirm_on_floor() accepted", ok, f"code={code}"):
                return rep.summary()

            ok, code = esp.request_odometry_reset()
            rep.check("odometry/reset accepted", ok, f"code={code}")

        start_odom = _wait_for_odom(esp, timeout_s=2.0) if use_odom else esp.get_odom()
        if use_odom and not rep.check(
            "Fresh initial OdomPose available for closed-loop goal",
            start_odom is not None,
        ):
            return rep.summary()

        if not args.dry_run:
            ok, code = esp.request_set_motion(0.0, 0.0)
            if not rep.check("Initial set_motion(0, 0) accepted", ok, f"code={code}"):
                return rep.summary()
            ok, code = esp.request_start()
            if not rep.check("locomotion/start accepted", ok, f"code={code}"):
                return rep.summary()
            walking_active = True

        if sender is not None:
            sender.connect()

        rep.section(
            f"2. Executing Goal: dist={args.distance:+.2f} m, "
            f"angle={args.angle_deg:+.1f} deg ({mode_tag})"
        )
        pending: TaskRequest | None = TaskRequest.start(
            SystemState.MANUAL_GOAL,
            distance_m=args.distance,
            angle_rad=angle_rad,
            speed_m_s=args.speed,
            turn_rad_s=args.turn_rate,
            use_odometry=use_odom,
        )

        t_start = time.monotonic()
        last_print = 0.0
        final_event = SystemEvent.IDLE
        final_msg = ""

        while True:
            t_now = time.monotonic()
            if (t_now - t_start) >= args.timeout_s:
                rep.check(
                    f"Goal completed within {args.timeout_s:.1f}s timeout",
                    False,
                    "timed out before completion",
                )
                break

            odom = esp.get_odom()
            sensors = SensorSnapshot(
                t_now=t_now,
                camera_cloud=PointCloud.empty(t_now),
                goal_obs=GoalObservation.not_detected(t_now),
                odom_pose=odom,
            )
            cmd, status = coordinator.step(sensors, pending_request=pending)
            pending = None
            final_event = status.event
            final_msg = status.message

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

            if t_now - last_print >= 1.0 or status.event in (
                SystemEvent.COMPLETED,
                SystemEvent.FAULT,
            ):
                last_print = t_now
                odom_str = (
                    f"({odom.x:+.3f}, {odom.y:+.3f}, yaw={math.degrees(odom.yaw):+.1f} deg)"
                    if odom is not None
                    else "None"
                )
                rep.info(
                    f"t={t_now - t_start:4.1f}s | event={status.event.value} | "
                    f"cmd=({cmd.forward_m_s:+.3f}, {cmd.turn_rad_s:+.3f}) | "
                    f"odom={odom_str} | esp={esp_state}"
                )

            if status.event == SystemEvent.COMPLETED:
                rep.check(
                    "ManualGoalTask reported COMPLETED",
                    True,
                    f"elapsed={t_now - t_start:.1f}s, msg={final_msg!r}",
                )
                break
            if status.event == SystemEvent.FAULT:
                rep.check("ManualGoalTask completed without FAULT", False, final_msg)
                break

            sleep_s = period_s - (time.monotonic() - t_now)
            if sleep_s > 0.0:
                time.sleep(sleep_s)

        if walking_active:
            ok, code = esp.request_stop(wait=True, timeout_s=15.0)
            rep.info(f"Post-goal request_stop -> accepted={ok}, code={code}")
            walking_active = False

        time.sleep(0.2)
        end_odom = esp.get_odom()
        if end_odom is not None and start_odom is not None:
            dx = end_odom.x - start_odom.x
            dy = end_odom.y - start_odom.y
            traveled = math.hypot(dx, dy)
            dyaw_deg = math.degrees(
                math.atan2(
                    math.sin(end_odom.yaw - start_odom.yaw),
                    math.cos(end_odom.yaw - start_odom.yaw),
                )
            )
            rep.info(
                f"Final odometry delta: dist={traveled:.3f} m (dx={dx:+.3f}, dy={dy:+.3f}), "
                f"dyaw={dyaw_deg:+.1f} deg | final_event={final_event.value}"
            )

    except KeyboardInterrupt:
        rep.warn("Aborted by operator (Ctrl+C).")
    except Exception as exc:
        rep.check("Unhandled runtime exception", False, f"{type(exc).__name__}: {exc}")
    finally:
        coordinator.shutdown()
        if sender is not None:
            sender.close()
        if walking_active:
            try:
                ok, code = esp.request_stop(wait=True, timeout_s=15.0)
                rep.info(f"request_stop -> accepted={ok}, code={code}")
            except KeyboardInterrupt:
                rep.warn("Second Ctrl+C during request_stop; continuing teardown.")
            except Exception as exc:
                rep.warn(f"request_stop failed during teardown: {exc}")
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
