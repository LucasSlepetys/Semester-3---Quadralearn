"""
Run from QuadraLearn_RPi/:

default (straight walk + in-place left turn with optional tape-measure error check):
python -m hw_tests.test_06_walking_odometry --port /dev/serial0

straight-line walk only (e.g. 0.015 m/s for 10 s, ~0.15 m):
python -m hw_tests.test_06_walking_odometry --port /dev/serial0 --skip-turn --speed 0.015 --walk-s 10

in-place turn only (e.g. 0.060 rad/s CCW for 8 s, ~27.5 deg):
python -m hw_tests.test_06_walking_odometry --port /dev/serial0 --skip-straight --turn-rate 0.060 --turn-s 8
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from collections.abc import Sequence
from typing import Any

from .common import (
    TestReporter,
    add_home_on_exit_arg,
    add_serial_args,
    is_finite_number,
    prompt_enter,
    prompt_enter_to_disable_pwm,
    safe_pause_in_place_client,
)

MAX_SENSOR_AGE_US = 250_000


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Stage 6 HW test: direct ESP32 walking & odometry accuracy verification "
            "(straight-line walk and in-place yaw turn)."
        )
    )
    add_serial_args(parser)
    add_home_on_exit_arg(parser)
    parser.add_argument(
        "--speed",
        type=float,
        default=0.015,
        help="Straight-line forward velocity in m/s (default: 0.015).",
    )
    parser.add_argument(
        "--walk-s",
        type=float,
        default=10.0,
        help="Duration of straight-line walk in seconds (default: 10.0).",
    )
    parser.add_argument(
        "--turn-rate",
        type=float,
        default=0.060,
        help="In-place yaw rate in rad/s (+CCW left, default: 0.060).",
    )
    parser.add_argument(
        "--turn-s",
        type=float,
        default=8.0,
        help="Duration of in-place turn in seconds (default: 8.0).",
    )
    parser.add_argument(
        "--skip-straight",
        action="store_true",
        help="Skip the straight-line walk subtest.",
    )
    parser.add_argument(
        "--skip-turn",
        action="store_true",
        help="Skip the in-place yaw turn subtest.",
    )
    parser.add_argument(
        "--no-measure",
        action="store_true",
        help="Skip interactive tape-measure / protractor comparison prompts.",
    )
    parser.add_argument(
        "--prepare-timeout",
        type=float,
        default=25.0,
        help="Seconds to wait for prepare OP_COMPLETED (default: 25.0).",
    )
    args = parser.parse_args(argv)
    if args.skip_straight and args.skip_turn:
        parser.error("Cannot set both --skip-straight and --skip-turn")
    for name in ("speed", "walk_s", "turn_rate", "turn_s", "prepare_timeout"):
        val = getattr(args, name)
        if not math.isfinite(val):
            parser.error(f"--{name.replace('_', '-')} must be finite")
    if args.walk_s <= 0.0 or args.turn_s <= 0.0 or args.prepare_timeout <= 0.0:
        parser.error("Durations and timeouts must be > 0")
    if args.speed == 0.0 and not args.skip_straight:
        parser.error("--speed must be non-zero unless --skip-straight is set")
    if args.turn_rate == 0.0 and not args.skip_turn:
        parser.error("--turn-rate must be non-zero unless --skip-turn is set")
    return args


def _valid_pose(pose: object) -> bool:
    if not isinstance(pose, dict):
        return False
    return all(
        is_finite_number(pose.get(k))
        for k in ("x_m", "y_m", "z_m", "roll_rad", "pitch_rad", "yaw_rad")
    )


def _format_pose(pose: dict[str, Any]) -> str:
    return (
        f"x={float(pose['x_m']):+.3f} m, y={float(pose['y_m']):+.3f} m, "
        f"yaw={math.degrees(float(pose['yaw_rad'])):+.1f} deg"
    )


def _safe_stop_walking(client: Any, rep: TestReporter) -> None:
    try:
        client.set_motion(0.0, 0.0)
    except KeyboardInterrupt:
        rep.warn("Second Ctrl+C during set_motion(0, 0); continuing teardown.")
    except Exception as exc:
        rep.warn(f"set_motion(0, 0) during stop failed: {exc}")
    try:
        reply = client.stop()
        code = str(reply.get("code", "UNKNOWN"))
        if not reply.get("accepted"):
            rep.warn(f"locomotion/stop rejected: code={code!r}")
            return
        if "ALREADY_" not in code:
            client.wait_for_completion("stop", reply["id"], timeout_s=15.0)
        rep.info(f"Walking stopped cleanly ({code}).")
    except KeyboardInterrupt:
        rep.warn("Second Ctrl+C during locomotion/stop; continuing teardown.")
    except Exception as exc:
        rep.warn(f"Could not complete locomotion/stop: {exc}")


def _prompt_optional_float(prompt: str) -> float | None:
    if not sys.stdin.isatty():
        return None
    while True:
        raw = input(f"\n>>> {prompt} [Enter to skip]: ").strip()
        if not raw:
            return None
        try:
            val = float(raw)
        except ValueError:
            print("    Please enter a valid number, or press Enter to skip.")
            continue
        if math.isfinite(val):
            return val


def _run_segment(
    client: Any,
    rep: TestReporter,
    *,
    label: str,
    forward_m_s: float,
    yaw_rate_rad_s: float,
    duration_s: float,
    home_on_exit: bool = False,
) -> dict[str, Any] | None:
    rep.section(label)
    reset_reply = client.request("odometry", "reset", {})
    if not rep.check(
        f"{label}: odometry/reset accepted",
        bool(reset_reply.get("accepted")),
        f"code={reset_reply.get('code')}",
    ):
        return None

    m_reply = client.set_motion(forward_m_s, yaw_rate_rad_s)
    if not rep.check(
        f"{label}: set_motion({forward_m_s:+.3f}, {yaw_rate_rad_s:+.3f}) accepted",
        bool(m_reply.get("accepted")),
        f"code={m_reply.get('code')}",
    ):
        return None

    s_reply = client.start()
    if not rep.check(
        f"{label}: locomotion/start accepted",
        bool(s_reply.get("accepted")),
        f"code={s_reply.get('code')}",
    ):
        return None

    t_start = time.monotonic()
    t_end = t_start + duration_s
    last_print = 0.0
    valid_samples = 0
    invalid_samples = 0
    max_age_us = 0
    fault_state: str | None = None
    final_pose: dict[str, Any] | None = None

    try:
        while time.monotonic() < t_end:
            t_now = time.monotonic()
            oreply = client.request("odometry", "get_snapshot", {})
            odata = oreply.get("data") if oreply.get("accepted") else None
            if (
                isinstance(odata, dict)
                and odata.get("quality") == "VALID"
                and _valid_pose(odata.get("pose"))
            ):
                valid_samples += 1
                final_pose = odata["pose"]
                age = odata.get("age_us")
                if isinstance(age, int):
                    max_age_us = max(max_age_us, age)
            else:
                invalid_samples += 1

            status, _ = client.latest_status()
            state = str(status.get("state", "UNKNOWN"))
            if state in ("STATE_FAULT_HOLD", "STATE_FAULT_STOPPING"):
                fault_state = state
                rep.warn(f"ESP32 entered {state}! problems={status.get('problem')}")
                break

            if t_now - last_print >= 1.0:
                last_print = t_now
                crawl = status.get("crawl", {}) if isinstance(status, dict) else {}
                pose_str = (
                    _format_pose(final_pose) if final_pose is not None else "None"
                )
                rep.info(
                    f"t={t_now - t_start:4.1f}s | state={state} | "
                    f"phase={crawl.get('phase')} steps={crawl.get('step_count')} | "
                    f"odom: {pose_str}"
                )

            time.sleep(0.08)
    finally:
        if home_on_exit:
            _safe_stop_walking(client, rep)
        else:
            safe_pause_in_place_client(client, rep)

    # Read one settled post-stop odometry snapshot
    time.sleep(0.2)
    settled = client.request("odometry", "get_snapshot", {})
    sdata = settled.get("data") if settled.get("accepted") else None
    if (
        isinstance(sdata, dict)
        and sdata.get("quality") == "VALID"
        and _valid_pose(sdata.get("pose"))
    ):
        final_pose = sdata["pose"]

    rep.check(
        f"{label}: completed without ESP32 fault",
        fault_state is None,
        f"fault_state={fault_state}" if fault_state else "no faults",
    )
    rep.check(
        f"{label}: odometry remained VALID and fresh",
        valid_samples >= 3 and invalid_samples == 0 and max_age_us <= MAX_SENSOR_AGE_US,
        f"valid={valid_samples}, invalid={invalid_samples}, max_age_us={max_age_us}",
    )
    if final_pose is not None:
        rep.info(f"{label} settled odometry: {_format_pose(final_pose)}")
    return final_pose


def _run(args: argparse.Namespace) -> int:
    from rpi.esp32_comm.robot_client import RobotClient

    rep = TestReporter("Stage 6 — Direct ESP32 Walking & Odometry Accuracy")
    client = RobotClient(args.port, baud=args.baud)
    pwm_active = False

    try:
        rep.section("1. Connect, Prepare & Place on Floor")
        client.connect()
        rep.check(
            "Connected & odometry route advertised",
            "odometry/get_snapshot" in client.info.get("read_services", []),
        )

        prompt_enter(
            "Support the robot on the stand (feet clear) with servo power ON.\n"
            "    Servos will move into standing stance."
        )
        pwm_active = True
        prep = client.prepare()
        prep_accepted = bool(prep.get("accepted"))
        prep_code = str(prep.get("code", "UNKNOWN"))
        if not prep_accepted and prep_code in (
            "NOT_CONNECTED",
            "LOCO_NOT_ALLOWED",
            "LOCO_ALREADY_DISABLED",
        ):
            pwm_active = False
        if not rep.check(
            "locomotion/prepare accepted",
            prep_accepted,
            f"code={prep_code}",
        ):
            return rep.summary()

        if "ALREADY_" not in prep_code:
            record = client.wait_for_completion(
                "prepare", prep["id"], timeout_s=args.prepare_timeout
            )
            if not rep.check(
                "locomotion/prepare reached OP_COMPLETED",
                record.get("result") == "OP_COMPLETED",
                f"record={record}",
            ):
                return rep.summary()

        prompt_enter(
            "Place the robot flat at your taped starting mark with clear floor space ahead."
        )
        conf = client.confirm_on_floor()
        if not rep.check(
            "locomotion/confirm_on_floor accepted",
            bool(conf.get("accepted")),
            f"code={conf.get('code')}",
        ):
            return rep.summary()

        # Verify ESP32 reports ready_for_start
        ready = False
        reasons: list[Any] = []
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            st = client.get_status().get("status", {})
            ready = bool(st.get("ready_for_start", False))
            reasons = list(st.get("readiness_reason", []))
            if ready:
                break
            time.sleep(0.1)

        if not rep.check(
            "ESP32 reports ready_for_start == True",
            ready,
            f"readiness_reason={reasons}" if not ready else "ready",
        ):
            return rep.summary()

        # Subtest A: Straight-line walk
        if not args.skip_straight:
            prompt_enter(
                f"Mark robot front/center position. Robot will walk at "
                f"{args.speed:+.3f} m/s for {args.walk_s:.1f} s "
                f"(~{abs(args.speed * args.walk_s):.2f} m)."
            )
            pose = _run_segment(
                client,
                rep,
                label="2. Straight-Line Walk",
                forward_m_s=args.speed,
                yaw_rate_rad_s=0.0,
                duration_s=args.walk_s,
                home_on_exit=args.home_on_exit,
            )
            if pose is not None:
                x_m = float(pose["x_m"])
                y_m = float(pose["y_m"])
                dist_m = math.hypot(x_m, y_m)
                expected_sign = 1.0 if args.speed > 0 else -1.0
                rep.check(
                    "Straight walk moved in expected X direction (> 2 cm)",
                    (x_m * expected_sign) > 0.02,
                    f"odom_x={x_m:+.3f} m, odom_y={y_m:+.3f} m, planar_dist={dist_m:.3f} m",
                )
                if not args.no_measure:
                    meas = _prompt_optional_float(
                        "Enter tape-measured straight travel distance in meters (e.g. 0.15)"
                    )
                    if meas is not None and meas > 0.0:
                        err_m = dist_m - meas
                        err_pct = 100.0 * err_m / meas
                        rep.info(
                            f"Odometry vs tape: odom={dist_m:.3f} m, "
                            f"measured={meas:.3f} m, error={err_m:+.3f} m ({err_pct:+.1f}%)"
                        )

        # Subtest B: In-place yaw turn
        if not args.skip_turn:
            prompt_enter(
                f"Note robot heading. Robot will turn in place at "
                f"{args.turn_rate:+.3f} rad/s for {args.turn_s:.1f} s "
                f"(~{math.degrees(args.turn_rate * args.turn_s):+.0f} deg)."
            )
            pose = _run_segment(
                client,
                rep,
                label="3. In-Place Yaw Turn",
                forward_m_s=0.0,
                yaw_rate_rad_s=args.turn_rate,
                duration_s=args.turn_s,
                home_on_exit=args.home_on_exit,
            )
            if pose is not None:
                yaw_rad = float(pose["yaw_rad"])
                expected_sign = 1.0 if args.turn_rate > 0 else -1.0
                rep.check(
                    "Yaw turn rotated in expected direction (> 5 deg)",
                    (yaw_rad * expected_sign) > math.radians(5.0),
                    f"odom_yaw={math.degrees(yaw_rad):+.1f} deg",
                )
                if not args.no_measure:
                    meas_deg = _prompt_optional_float(
                        "Enter measured rotation in degrees (+CCW left, -CW right, e.g. 28)"
                    )
                    if meas_deg is not None and abs(meas_deg) > 1e-3:
                        odom_deg = math.degrees(yaw_rad)
                        err_deg = odom_deg - meas_deg
                        rep.info(
                            f"Yaw vs measured: odom={odom_deg:+.1f} deg, "
                            f"measured={meas_deg:+.1f} deg, error={err_deg:+.1f} deg"
                        )

    except KeyboardInterrupt:
        rep.warn("Aborted by operator (Ctrl+C).")
    except Exception as exc:
        rep.check("Unhandled runtime exception", False, f"{type(exc).__name__}: {exc}")
    finally:
        if pwm_active:
            if args.home_on_exit:
                _safe_stop_walking(client, rep)
            else:
                safe_pause_in_place_client(client, rep)
            prompt_enter_to_disable_pwm(client, rep, pwm_active=pwm_active)
        client.close()
        rep.info("Serial link closed.")

    return rep.summary()


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    return _run(args)


if __name__ == "__main__":
    sys.exit(main())
