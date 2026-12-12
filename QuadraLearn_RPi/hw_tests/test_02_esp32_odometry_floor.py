"""
Run from QuadraLearn_RPi/:

default (guided prepare -> confirm_on_floor -> 3 s odom check -> reset):
python -m hw_tests.test_02_esp32_odometry_floor --port /dev/serial0

custom sample window and drift limit:
python -m hw_tests.test_02_esp32_odometry_floor --port /dev/serial0 --sample-s 5 --max-drift-m 0.03
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from collections.abc import Sequence

from .common import (
    TestReporter,
    add_serial_args,
    is_finite_number,
    prompt_enter,
    safe_disable_pwm,
)

MAX_SENSOR_AGE_US = 250_000


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Stage 2 HW test: guided prepare -> confirm_on_floor -> live ESP32 "
            "odometry tracking & reset verification (no walking)."
        )
    )
    add_serial_args(parser)
    parser.add_argument(
        "--prepare-timeout",
        type=float,
        default=25.0,
        help="Seconds to wait for prepare OP_COMPLETED (default: 25.0).",
    )
    parser.add_argument(
        "--sample-s",
        type=float,
        default=3.0,
        help="Seconds to sample stationary floor odometry (default: 3.0).",
    )
    parser.add_argument(
        "--max-drift-m",
        type=float,
        default=0.03,
        help="Max allowed stationary XY drift in meters (default: 0.03).",
    )
    args = parser.parse_args(argv)
    if not math.isfinite(args.prepare_timeout) or args.prepare_timeout <= 0.0:
        parser.error("--prepare-timeout must be finite and > 0")
    if not math.isfinite(args.sample_s) or args.sample_s <= 0.0:
        parser.error("--sample-s must be finite and > 0")
    if not math.isfinite(args.max_drift_m) or args.max_drift_m <= 0.0:
        parser.error("--max-drift-m must be finite and > 0")
    return args


def _format_pose(pose: dict) -> str:
    return (
        f"x={pose['x_m']:+.4f} m, y={pose['y_m']:+.4f} m, z={pose['z_m']:+.4f} m, "
        f"roll={math.degrees(pose['roll_rad']):+.1f} deg, "
        f"pitch={math.degrees(pose['pitch_rad']):+.1f} deg, "
        f"yaw={math.degrees(pose['yaw_rad']):+.1f} deg"
    )


def _valid_pose(pose: object) -> bool:
    if not isinstance(pose, dict):
        return False
    return all(
        is_finite_number(pose.get(k))
        for k in ("x_m", "y_m", "z_m", "roll_rad", "pitch_rad", "yaw_rad")
    )


def _run(args: argparse.Namespace) -> int:
    from rpi.esp32_comm.robot_client import RobotClient

    rep = TestReporter("Stage 2 — ESP32 Floor Odometry Bring-Up & Reset")
    client = RobotClient(args.port, baud=args.baud)
    pwm_active = False

    try:
        # 1. Connect
        rep.section("1. Connect")
        client.connect()
        services = client.info.get("read_services", [])
        if not rep.check(
            "Connected & odometry route advertised",
            "odometry/get_snapshot" in services,
            f"read_services={services}",
        ):
            return rep.summary()

        status, _ = client.latest_status()
        rep.info(f"Initial locomotion state: {status.get('state')!r}")

        # 2. Prepare on stand
        rep.section("2. Prepare Stance (On Stand)")
        prompt_enter(
            "Hold/support the robot on the stand with ALL FOUR FEET CLEAR of the ground.\n"
            "    Servos will energize and move smoothly into standing stance."
        )
        prep = client.prepare()
        prep_code = str(prep.get("code", "UNKNOWN"))
        if not rep.check(
            "locomotion/prepare accepted",
            bool(prep.get("accepted")),
            f"code={prep_code}",
        ):
            return rep.summary()
        pwm_active = True

        if prep_code.startswith("ALREADY_"):
            rep.info(f"Robot already prepared ({prep_code}); skipping wait.")
        else:
            rep.info(
                f"Waiting for prepare completion (request_id={prep.get('id')}, "
                f"timeout={args.prepare_timeout:.0f}s)..."
            )
            record = client.wait_for_completion(
                "prepare", prep["id"], timeout_s=args.prepare_timeout
            )
            rep.check(
                "prepare reached OP_COMPLETED",
                record.get("result") == "OP_COMPLETED",
                f"record={record}",
            )

        status_after_prep = client.get_status().get("status", {})
        rep.info(f"State after prepare: {status_after_prep.get('state')!r}")

        # Verify odometry stays gated while still in stand
        if status_after_prep.get("state") == "STATE_WAITING_FOR_FLOOR":
            pre_floor = client.request("odometry", "get_snapshot", {})
            pre_data = pre_floor.get("data", {})
            rep.check(
                "Odometry remains UNAVAILABLE before confirm_on_floor",
                pre_data.get("quality") == "UNAVAILABLE",
                f"quality={pre_data.get('quality')!r}, status={pre_data.get('status')!r}",
            )

        # 3. Confirm on floor
        rep.section("3. Place on Floor & confirm_on_floor")
        prompt_enter(
            "Set the robot gently and flat on the floor with all four feet seated."
        )
        conf = client.confirm_on_floor()
        if not rep.check(
            "locomotion/confirm_on_floor accepted",
            bool(conf.get("accepted")),
            f"code={conf.get('code')}",
        ):
            return rep.summary()

        # Wait up to 1.0 s for odometry_service to publish first VALID pose
        first_odom: dict | None = None
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            r = client.request("odometry", "get_snapshot", {})
            d = r.get("data")
            if (
                r.get("accepted")
                and isinstance(d, dict)
                and d.get("quality") == "VALID"
                and _valid_pose(d.get("pose"))
            ):
                first_odom = d
                break
            time.sleep(0.04)

        if not rep.check(
            "Odometry switched to VALID after confirm_on_floor",
            first_odom is not None,
            (
                "still UNAVAILABLE after 1.0s (check IMU & 12 feedback channels in Stage 1)"
                if first_odom is None
                else f"epoch={first_odom.get('reset_epoch')}, {_format_pose(first_odom['pose'])}"
            ),
        ):
            return rep.summary()

        assert first_odom is not None
        epoch_before_reset = int(first_odom["reset_epoch"])

        # 4. Live stationary sampling
        rep.section(f"4. Live Stationary Sampling ({args.sample_s:.1f}s)")
        rep.info("Keep the robot completely still on the floor...")
        unique_ts: list[int] = []
        last_ts: int | None = None
        monotonic_ok = True
        max_age_us = 0
        max_xy_drift = 0.0
        max_yaw_drift = 0.0
        invalid_samples = 0
        latest_pose = first_odom["pose"]

        t_start = time.monotonic()
        t_end = t_start + args.sample_s
        while time.monotonic() < t_end:
            r = client.request("odometry", "get_snapshot", {})
            d = r.get("data") if r.get("accepted") else None
            if (
                not isinstance(d, dict)
                or d.get("quality") != "VALID"
                or not _valid_pose(d.get("pose"))
            ):
                invalid_samples += 1
            else:
                ts = d.get("sampled_at_us")
                age = d.get("age_us")
                pose = d["pose"]
                latest_pose = pose
                if isinstance(age, int):
                    max_age_us = max(max_age_us, age)
                if isinstance(ts, int):
                    if last_ts is not None and ts < last_ts:
                        monotonic_ok = False
                    if ts != last_ts:
                        unique_ts.append(ts)
                        last_ts = ts
                xy_drift = math.hypot(float(pose["x_m"]), float(pose["y_m"]))
                yaw_drift = abs(float(pose["yaw_rad"]))
                max_xy_drift = max(max_xy_drift, xy_drift)
                max_yaw_drift = max(max_yaw_drift, yaw_drift)
            time.sleep(0.04)

        elapsed = max(1e-3, time.monotonic() - t_start)
        est_hz = len(unique_ts) / elapsed
        rep.info(
            f"Captured {len(unique_ts)} unique poses (~{est_hz:.1f} Hz sampled), "
            f"invalid={invalid_samples}, max_age_us={max_age_us}, "
            f"final: {_format_pose(latest_pose)}"
        )
        rep.check(
            "All sampled floor poses VALID",
            invalid_samples == 0,
            f"invalid_samples={invalid_samples}",
        )
        rep.check(
            "ESP32 sampled_at_us advancing monotonically",
            monotonic_ok and len(unique_ts) >= 5,
            f"unique_samples={len(unique_ts)}, monotonic={monotonic_ok}",
        )
        rep.check(
            "Pose freshness <= 250 ms",
            max_age_us <= MAX_SENSOR_AGE_US,
            f"max_age_us={max_age_us}",
        )
        rep.check(
            f"Stationary XY drift <= {args.max_drift_m:.3f} m",
            max_xy_drift <= args.max_drift_m,
            f"max_xy_drift={max_xy_drift:.4f} m, max_yaw_drift={math.degrees(max_yaw_drift):.2f} deg",
        )

        # 5. Live odometry/reset
        rep.section("5. Live odometry/reset")
        reset_reply = client.request("odometry", "reset", {})
        rdata = reset_reply.get("data") if reset_reply.get("accepted") else None
        reset_ok = (
            bool(reset_reply.get("accepted"))
            and isinstance(rdata, dict)
            and rdata.get("quality") == "VALID"
            and _valid_pose(rdata.get("pose"))
        )
        rep.check(
            "odometry/reset accepted with VALID pose",
            reset_ok,
            f"code={reset_reply.get('code')}",
        )
        if reset_ok:
            assert isinstance(rdata, dict)
            new_epoch = int(rdata["reset_epoch"])
            rpose = rdata["pose"]
            rep.check(
                "reset_epoch incremented",
                new_epoch == epoch_before_reset + 1,
                f"{epoch_before_reset} -> {new_epoch}",
            )
            rep.check(
                "Pose re-zeroed (|x|, |y| < 1 mm, |yaw| < 0.01 rad)",
                abs(float(rpose["x_m"])) < 1e-3
                and abs(float(rpose["y_m"])) < 1e-3
                and abs(float(rpose["yaw_rad"])) < 1e-2,
                _format_pose(rpose),
            )

    except KeyboardInterrupt:
        rep.warn("Aborted by operator (Ctrl+C).")
    except Exception as exc:
        rep.check("Unhandled runtime exception", False, f"{type(exc).__name__}: {exc}")
    finally:
        if pwm_active:
            safe_disable_pwm(client, rep, prompt_operator=True)
        client.close()
        rep.info("Serial link closed.")

    return rep.summary()


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    return _run(args)


if __name__ == "__main__":
    sys.exit(main())
