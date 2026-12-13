"""
Run from QuadraLearn_RPi/:

stand mode (IMU polling + manual tilt sign check, PWM stays OFF):
python -m hw_tests.test_03_esp32_interface --port /dev/serial0

stand mode without manual tilt prompts:
python -m hw_tests.test_03_esp32_interface --port /dev/serial0 --skip-tilt-check

full floor test (includes prepare -> confirm_on_floor -> get_odom -> reset -> disable_pwm):
python -m hw_tests.test_03_esp32_interface --port /dev/serial0 --floor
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
            "Stage 3 HW test: verify Esp32Interface background polling, "
            "non-blocking getters, IMU tilt signs, and optional --floor odometry."
        )
    )
    add_serial_args(parser)
    parser.add_argument(
        "--poll-hz",
        type=float,
        default=15.0,
        help="Esp32Interface background poll frequency in Hz (default: 15.0).",
    )
    parser.add_argument(
        "--floor",
        action="store_true",
        help="Also run guided prepare -> confirm_on_floor -> get_odom -> reset -> disable_pwm.",
    )
    parser.add_argument(
        "--skip-tilt-check",
        action="store_true",
        help="Skip interactive manual pitch/roll sign check.",
    )
    args = parser.parse_args(argv)
    if not math.isfinite(args.poll_hz) or args.poll_hz <= 0.0:
        parser.error("--poll-hz must be finite and > 0")
    return args


def _wait_for_imu(esp, timeout_s: float = 2.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        imu = esp.get_imu()
        if imu is not None:
            return imu
        time.sleep(0.02)
    return None


def _wait_for_odom(esp, timeout_s: float = 2.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        odom = esp.get_odom()
        if odom is not None:
            return odom
        time.sleep(0.02)
    return None


def _safe_interface_disable_pwm(esp, rep: TestReporter) -> None:
    if sys.stdin.isatty():
        try:
            prompt_enter(
                "Support the robot so it will not drop when servo PWM is disabled"
            )
        except KeyboardInterrupt:
            rep.warn("Second Ctrl+C received; closing link WITHOUT disable_pwm.")
            return
    ok, code = esp.request_disable_pwm()
    if ok:
        rep.info(f"PWM disabled via Esp32Interface ({code}).")
    else:
        rep.warn(f"request_disable_pwm failed: code={code!r}")


def _run(args: argparse.Namespace) -> int:
    from rpi.esp32_comm.esp32_interface import Esp32Interface, Esp32InterfaceConfig

    rep = TestReporter(
        "Stage 3 — Esp32Interface Thread, Tilt Signs & Serialized Commands"
    )
    cfg = Esp32InterfaceConfig(poll_hz=args.poll_hz)
    esp = Esp32Interface.from_port(args.port, baud=args.baud, config=cfg)
    pwm_active = False

    try:
        # 1. Start polling thread
        rep.section("1. Start Esp32Interface")
        esp.start()
        rep.check("Esp32Interface started & healthy", esp.is_healthy)

        imu0 = _wait_for_imu(esp, timeout_s=2.0)
        if not rep.check(
            "Received fresh ImuReading via get_imu()",
            imu0 is not None,
            (
                "timed out waiting for VALID IMU"
                if imu0 is None
                else (
                    f"roll={math.degrees(imu0.roll):+.1f} deg, "
                    f"pitch={math.degrees(imu0.pitch):+.1f} deg, "
                    f"yaw={math.degrees(imu0.yaw):+.1f} deg, "
                    f"epoch={esp.imu_reference_epoch}"
                )
            ),
        ):
            return rep.summary()

        # 2. Non-blocking 10 Hz read loop
        rep.section("2. Non-Blocking 10 Hz Read Stability (2.0s)")
        imu_hits = 0
        max_call_ms = 0.0
        t_end = time.monotonic() + 2.0
        while time.monotonic() < t_end:
            t0 = time.monotonic()
            imu = esp.get_imu()
            roll, pitch = esp.get_tilt_rad()
            _ = esp.get_odom()
            dt_ms = (time.monotonic() - t0) * 1000.0
            max_call_ms = max(max_call_ms, dt_ms)
            if imu is not None and math.isfinite(roll) and math.isfinite(pitch):
                imu_hits += 1
            time.sleep(0.1)

        rep.check(
            "Getters stayed non-blocking (< 5 ms) and healthy",
            esp.is_healthy and max_call_ms < 5.0 and imu_hits >= 15,
            f"imu_hits={imu_hits}, max_getter_ms={max_call_ms:.2f}, last_error={esp.last_error!r}",
        )

        # 3. Interactive IMU tilt sign check (matches CameraInterface._body_rotation)
        if not args.skip_tilt_check:
            rep.section("3. IMU Tilt Sign Check (Body Frame +X fwd, +Y left, +Z up)")
            prompt_enter("Hold the robot LEVEL on the stand")
            base_roll, base_pitch = esp.get_tilt_rad()
            rep.info(
                f"Level baseline: roll={math.degrees(base_roll):+.1f} deg, "
                f"pitch={math.degrees(base_pitch):+.1f} deg"
            )

            prompt_enter("Tilt the robot NOSE DOWN by ~15-25 degrees and hold steady")
            _, down_pitch = esp.get_tilt_rad()
            dp = down_pitch - base_pitch
            rep.check(
                "Nose-down tilt produces POSITIVE pitch delta",
                dp > math.radians(5.0),
                f"delta_pitch={math.degrees(dp):+.1f} deg",
            )

            prompt_enter(
                "Tilt the robot LEFT SIDE UP (right side down) by ~15-25 degrees and hold"
            )
            up_roll, _ = esp.get_tilt_rad()
            dr = up_roll - base_roll
            rep.check(
                "Left-side-up tilt produces POSITIVE roll delta",
                dr > math.radians(5.0),
                f"delta_roll={math.degrees(dr):+.1f} deg",
            )

        # 4. Optional floor odometry + serialized commands
        if args.floor:
            rep.section("4. Floor Odometry & Serialized Commands (--floor)")
            prompt_enter("Support the robot on the stand with feet clear for prepare()")
            pwm_active = True
            ok, code = esp.request_prepare(wait=True, timeout_s=25.0)
            if not ok and code in (
                "NOT_CONNECTED",
                "LOCO_NOT_ALLOWED",
                "LOCO_ALREADY_DISABLED",
            ):
                pwm_active = False
            if not rep.check(
                "request_prepare(wait=True) succeeded", ok, f"code={code}"
            ):
                return rep.summary()

            prompt_enter("Place the robot flat on the floor for confirm_on_floor()")
            ok, code = esp.request_confirm_on_floor()
            if not rep.check(
                "request_confirm_on_floor() succeeded", ok, f"code={code}"
            ):
                return rep.summary()

            odom = _wait_for_odom(esp, timeout_s=2.0)
            if not rep.check(
                "get_odom() returned fresh OdomPose",
                odom is not None,
                (
                    "timed out"
                    if odom is None
                    else (
                        f"x={odom.x:+.4f}, y={odom.y:+.4f}, z={odom.z:+.4f}, "
                        f"yaw={math.degrees(odom.yaw):+.1f} deg, epoch={esp.odom_reset_epoch}"
                    )
                ),
            ):
                return rep.summary()

            epoch_before = esp.odom_reset_epoch
            ok, code = esp.request_odometry_reset()
            rep.check(
                "request_odometry_reset() succeeded during live polling",
                ok and esp.odom_reset_epoch == (epoch_before or 0) + 1,
                f"code={code}, epoch {epoch_before} -> {esp.odom_reset_epoch}",
            )

            _safe_interface_disable_pwm(esp, rep)
            pwm_active = False
            rep.check(
                "get_odom() cleared to None after disable_pwm",
                esp.get_odom() is None,
            )

    except KeyboardInterrupt:
        rep.warn("Aborted by operator (Ctrl+C).")
    except Exception as exc:
        rep.check("Unhandled runtime exception", False, f"{type(exc).__name__}: {exc}")
    finally:
        if pwm_active:
            _safe_interface_disable_pwm(esp, rep)
        esp.stop()
        rep.info("Esp32Interface stopped cleanly.")

    return rep.summary()


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    return _run(args)


if __name__ == "__main__":
    sys.exit(main())
