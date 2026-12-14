"""
Run from QuadraLearn_RPi/:

1) Dry-run first (verify PC keyboard UDP + deadman stop with robot stationary):
python -m hw_tests.test_07_teleop_task --port /dev/serial0 --teleop-port 5006 --dry-run

2) Live walking teleop (launch `python -m pc.teleop_sender --rpi-ip <RPI-IP> --port 5006` on PC):
python -m hw_tests.test_07_teleop_task --port /dev/serial0 --teleop-port 5006

3) Live walking teleop + PC 2D visualizer telemetry:
python -m hw_tests.test_07_teleop_task --port /dev/serial0 --teleop-port 5006 --pc-ip <PC-IP>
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
            "Stage 7 HW test: verify ManualTeleopTask via SystemCoordinator, "
            "PC UDP keyboard sender, deadman stop, and ESP32 locomotion sink."
        )
    )
    add_serial_args(parser)
    parser.add_argument(
        "--teleop-port",
        type=int,
        default=5006,
        help="Local UDP port listening for PC teleop keys (default: 5006).",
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
        "--hz",
        type=float,
        default=10.0,
        help="Coordinator loop frequency in Hz (default: 10.0).",
    )
    parser.add_argument(
        "--max-forward",
        type=float,
        default=0.015,
        help="Forward/backward teleop speed limit in m/s (default: 0.015).",
    )
    parser.add_argument(
        "--max-turn",
        type=float,
        default=0.060,
        help="Yaw turn teleop speed limit in rad/s (default: 0.060).",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Run coordinator & print teleop commands WITHOUT starting ESP32 walking.",
    )
    args = parser.parse_args(argv)
    if not (1 <= args.teleop_port <= 65535):
        parser.error("--teleop-port must be between 1 and 65535")
    if not (1 <= args.telemetry_port <= 65535):
        parser.error("--telemetry-port must be between 1 and 65535")
    if not math.isfinite(args.hz) or args.hz <= 0.0:
        parser.error("--hz must be finite and > 0")
    if not math.isfinite(args.max_forward) or args.max_forward <= 0.0:
        parser.error("--max-forward must be finite and > 0")
    if not math.isfinite(args.max_turn) or args.max_turn <= 0.0:
        parser.error("--max-turn must be finite and > 0")
    return args


def _safe_interface_teardown(
    esp, rep: TestReporter, *, walking: bool, pwm: bool
) -> None:
    if walking:
        try:
            ok, code = esp.request_stop(wait=True, timeout_s=15.0)
            rep.info(f"request_stop -> accepted={ok}, code={code}")
        except KeyboardInterrupt:
            rep.warn("Second Ctrl+C during request_stop; continuing teardown.")
        except Exception as exc:
            rep.warn(f"request_stop failed during teardown: {exc}")
    if pwm:
        if sys.stdin.isatty():
            try:
                prompt_enter("Support robot before disabling servo PWM")
                ok, code = esp.request_disable_pwm()
                rep.info(f"request_disable_pwm -> accepted={ok}, code={code}")
            except KeyboardInterrupt:
                rep.warn("Second Ctrl+C received; closing without disable_pwm.")
            except Exception as exc:
                rep.warn(f"request_disable_pwm failed during teardown: {exc}")
        else:
            try:
                ok, code = esp.request_disable_pwm()
                rep.info(f"request_disable_pwm -> accepted={ok}, code={code}")
            except KeyboardInterrupt:
                rep.warn("Second Ctrl+C received; closing without disable_pwm.")
            except Exception as exc:
                rep.warn(f"request_disable_pwm failed during teardown: {exc}")


def _run(args: argparse.Namespace) -> int:
    from rpi.contracts import GoalObservation, PointCloud, SystemState, TaskRequest
    from rpi.coordinator import (
        ManualTeleopConfig,
        ManualTeleopTask,
        SensorSnapshot,
        SystemCoordinator,
    )
    from rpi.esp32_comm.esp32_interface import Esp32Interface
    from rpi.pc_comm.telemetry_sender import RPiWifiSender, SenderConfig
    from rpi.pc_comm.teleop_receiver import RPiTeleopReceiver, TeleopReceiverConfig

    rep = TestReporter(
        "Stage 7 — ManualTeleopTask via SystemCoordinator"
        + (" [DRY-RUN]" if args.dry_run else "")
    )
    esp = Esp32Interface.from_port(args.port, baud=args.baud)
    receiver = RPiTeleopReceiver(TeleopReceiverConfig(port=args.teleop_port))
    teleop_task = ManualTeleopTask(
        receiver=receiver,
        config=ManualTeleopConfig(
            max_forward_m_s=args.max_forward,
            max_turn_rad_s=args.max_turn,
        ),
    )
    sender = (
        RPiWifiSender(SenderConfig(pc_ip=args.pc_ip.strip(), port=args.telemetry_port))
        if args.pc_ip
        else None
    )
    coordinator = SystemCoordinator(
        tasks={SystemState.MANUAL_TELEOP: teleop_task},
        telemetry_sender=sender,
        locomotion_sink=None if args.dry_run else esp.send_motion_command,
    )

    period_s = 1.0 / args.hz
    pwm_active = False
    walking_active = False
    nonzero_ticks = 0
    zero_after_motion = False

    try:
        rep.section("1. Start ESP32 & Prepare Robot")
        esp.start()
        rep.check("Esp32Interface started & healthy", esp.is_healthy)

        if not args.dry_run:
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

            prompt_enter("Place robot flat on the floor with clear space around it")
            ok, code = esp.request_confirm_on_floor()
            if not rep.check("confirm_on_floor() accepted", ok, f"code={code}"):
                return rep.summary()

            esp.request_odometry_reset()
            ok, code = esp.request_set_motion(0.0, 0.0)
            if not rep.check("Initial set_motion(0, 0) accepted", ok, f"code={code}"):
                return rep.summary()

            ok, code = esp.request_start()
            if not rep.check("locomotion/start accepted", ok, f"code={code}"):
                return rep.summary()
            walking_active = True

        if sender is not None:
            sender.connect()
            rep.info(f"Telemetry streaming to {args.pc_ip}:{args.telemetry_port}")

        rep.section("2. Live Keyboard Teleoperation (Ctrl+C to stop)")
        rep.info(
            f"Listening for PC teleop keys on UDP port {args.teleop_port}.\n"
            f"       On PC run: python -m pc.teleop_sender --rpi-ip <RPI-IP> --port {args.teleop_port}\n"
            "       Keys: W/S forward/back, A/D turn left/right (release keys -> deadman stop)."
        )

        pending: TaskRequest | None = TaskRequest.start(SystemState.MANUAL_TELEOP)
        last_print = 0.0
        was_moving = False

        while True:
            t_now = time.monotonic()
            odom = esp.get_odom()
            sensors = SensorSnapshot(
                t_now=t_now,
                camera_cloud=PointCloud.empty(t_now),
                goal_obs=GoalObservation.not_detected(t_now),
                odom_pose=odom,
            )
            cmd, status = coordinator.step(sensors, pending_request=pending)
            pending = None

            is_moving = (cmd.forward_m_s != 0.0) or (cmd.turn_rad_s != 0.0)
            if is_moving:
                nonzero_ticks += 1
            elif was_moving:
                zero_after_motion = True

            # Check ESP32 health & fault states
            esp_state = "UNKNOWN"
            st_pair = esp.get_locomotion_status()
            if st_pair is not None:
                esp_state = str(st_pair[0].get("state", "UNKNOWN"))
            if not esp.is_healthy:
                rep.check(
                    "ESP32 link remained healthy", False, f"last_error={esp.last_error}"
                )
                break
            if esp_state in ("STATE_FAULT_HOLD", "STATE_FAULT_STOPPING"):
                rep.check("ESP32 remained fault-free", False, f"esp_state={esp_state}")
                break

            if (is_moving != was_moving) or (t_now - last_print >= 1.0):
                last_print = t_now
                odom_str = (
                    f"({odom.x:+.2f}, {odom.y:+.2f}, yaw={math.degrees(odom.yaw):+.1f} deg)"
                    if odom is not None
                    else "None"
                )
                err_str = (
                    f" | motion_err={esp.last_motion_error}"
                    if esp.last_motion_error
                    else ""
                )
                rep.info(
                    f"mode={status.state.value} | cmd=({cmd.forward_m_s:+.3f} m/s, "
                    f"{cmd.turn_rad_s:+.3f} rad/s) | esp={esp_state} | odom={odom_str}{err_str}"
                )
            was_moving = is_moving

            sleep_s = period_s - (time.monotonic() - t_now)
            if sleep_s > 0.0:
                time.sleep(sleep_s)

    except KeyboardInterrupt:
        rep.info("Teleop stopped by operator.")
        rep.check(
            "Received at least one non-zero teleop motion command",
            nonzero_ticks > 0,
            f"nonzero_ticks={nonzero_ticks}",
        )
        rep.check(
            "Deadman / key-release returned command to zero",
            zero_after_motion or nonzero_ticks == 0,
            f"zero_after_motion={zero_after_motion}",
        )
    except Exception as exc:
        rep.check("Unhandled runtime exception", False, f"{type(exc).__name__}: {exc}")
    finally:
        coordinator.shutdown()
        if sender is not None:
            sender.close()
        _safe_interface_teardown(esp, rep, walking=walking_active, pwm=pwm_active)
        esp.stop()
        rep.info("All interfaces stopped cleanly.")

    return rep.summary()


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    return _run(args)


if __name__ == "__main__":
    sys.exit(main())
