"""
Run from QuadraLearn_RPi/:

default (5 s heartbeat hold, PWM stays OFF):
python -m hw_tests.test_01_esp32_link --port /dev/serial0

longer stability hold:
python -m hw_tests.test_01_esp32_link --port /dev/serial0 --hold-s 15
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from collections.abc import Sequence

from .common import TestReporter, add_luna_arg, add_serial_args, is_finite_number

MAX_SENSOR_AGE_US = 250_000
EXPECTED_LEGS = ("FL", "FR", "RL", "RR")


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Stage 1 HW test: verify ESP32 UART link, heartbeats, system/get_info, "
            "IMU, servo feedback, and stand-mode odometry gating (PWM stays OFF)."
        )
    )
    add_serial_args(parser)
    add_luna_arg(parser)
    parser.add_argument(
        "--hold-s",
        type=float,
        default=5.0,
        help="Seconds to hold link open to verify 250 ms heartbeats (default: 5.0).",
    )
    args = parser.parse_args(argv)
    if not math.isfinite(args.hold_s) or args.hold_s <= 0.0:
        parser.error("--hold-s must be finite and > 0")
    return args


def _run(args: argparse.Namespace) -> int:
    from rpi.esp32_comm.robot_client import RobotClient

    rep = TestReporter("Stage 1 — ESP32 Link, Heartbeat & Read-Only Sensors")
    client = RobotClient(args.port, baud=args.baud)

    try:
        # 1. Connect & firmware capability check
        rep.section("1. Connect & system/get_info")
        rep.info(f"Opening {args.port} @ {args.baud} baud...")
        client.connect()
        rep.check("UART connect + initial heartbeat + status", True)

        info = client.info if isinstance(client.info, dict) else {}
        hb_int = info.get("heartbeat_interval_us")
        hb_tmo = info.get("heartbeat_timeout_us")
        services = info.get("read_services", [])
        rep.info(
            f"heartbeat_interval_us={hb_int}, heartbeat_timeout_us={hb_tmo}, "
            f"read_services={services}"
        )
        rep.check(
            "Valid heartbeat timing advertised",
            isinstance(hb_int, int) and isinstance(hb_tmo, int) and 0 < hb_int < hb_tmo,
            f"interval={hb_int}, timeout={hb_tmo}",
        )
        rep.check(
            "Odometry route registered in firmware",
            isinstance(services, list) and "odometry/get_snapshot" in services,
            f"read_services={services}",
        )

        status0, status_age = client.latest_status()
        boot_id0 = status0.get("boot_id")
        state0 = status0.get("state")
        rep.info(
            f"Initial locomotion state={state0!r}, boot_id={boot_id0!r}, "
            f"cache_age={status_age:.3f}s"
        )

        # 2. Heartbeat & link stability hold
        rep.section(f"2. Heartbeat & Link Stability ({args.hold_s:.1f}s)")
        t_end = time.monotonic() + args.hold_s
        status_polls = 0
        boot_id_stable = True
        while time.monotonic() < t_end:
            reply = client.get_status()
            if not reply.get("accepted"):
                rep.check(
                    "Periodic locomotion/get_status accepted",
                    False,
                    f"code={reply.get('code')}",
                )
                break
            status_polls += 1
            cur_boot = reply.get("status", {}).get("boot_id")
            if boot_id0 is not None and cur_boot != boot_id0:
                boot_id_stable = False
            time.sleep(min(0.5, max(0.0, t_end - time.monotonic())))

        rep.check(
            "Heartbeat hold completed without link drop",
            status_polls > 0,
            f"{status_polls} status replies over {args.hold_s:.1f}s",
        )
        rep.check(
            "ESP32 boot_id unchanged (no reboot/brownout)",
            boot_id_stable,
            f"boot_id={boot_id0!r}",
        )

        # 3. IMU snapshot check
        rep.section("3. IMU Snapshot (imu/get_snapshot)")
        imu_reply = client.get_imu()
        imu_ok = bool(imu_reply.get("accepted")) and isinstance(
            imu_reply.get("data"), dict
        )
        rep.check(
            "imu/get_snapshot accepted",
            imu_ok,
            f"code={imu_reply.get('code')}",
        )
        if imu_ok:
            data = imu_reply["data"]
            axis_ok = True
            vals: dict[str, float] = {}
            ages: dict[str, int] = {}
            for axis in ("roll", "pitch", "yaw"):
                rec = data.get(axis)
                if not isinstance(rec, dict):
                    axis_ok = False
                    continue
                val = rec.get("value_rad")
                age = rec.get("age_us")
                qual = rec.get("quality")
                if (
                    qual == "VALID"
                    and is_finite_number(val)
                    and isinstance(age, int)
                    and 0 <= age <= MAX_SENSOR_AGE_US
                ):
                    vals[axis] = float(val)
                    ages[axis] = age
                else:
                    axis_ok = False
                    rep.warn(
                        f"IMU {axis}: quality={qual!r}, value_rad={val!r}, age_us={age!r}"
                    )

            rep.check(
                "IMU roll/pitch/yaw VALID and fresh (<= 250 ms)",
                axis_ok and len(vals) == 3,
                (
                    f"roll={math.degrees(vals['roll']):+.1f} deg, "
                    f"pitch={math.degrees(vals['pitch']):+.1f} deg, "
                    f"yaw={math.degrees(vals['yaw']):+.1f} deg, "
                    f"max_age_us={max(ages.values())}, "
                    f"ref_epoch={data.get('reference_epoch')}"
                    if len(vals) == 3
                    else "one or more axes invalid/stale"
                ),
            )
            gyro = data.get("gyro")
            if isinstance(gyro, dict):
                rep.info(
                    f"IMU gyro: quality={gyro.get('quality')!r}, "
                    f"xyz_rad_s={gyro.get('xyz_rad_s')}, age_us={gyro.get('age_us')}"
                )

        # 4. Servo feedback snapshot check
        rep.section("4. Servo Feedback Snapshot (feedback/get_snapshot)")
        fb_reply = client.get_feedback()
        fb_ok = bool(fb_reply.get("accepted")) and isinstance(
            fb_reply.get("data"), dict
        )
        rep.check(
            "feedback/get_snapshot accepted",
            fb_ok,
            f"code={fb_reply.get('code')}",
        )
        if fb_ok:
            joints_map = fb_reply["data"].get("joint")
            if isinstance(joints_map, dict):
                valid_count = 0
                total_count = 0
                bad_joints: list[str] = []
                for leg in EXPECTED_LEGS:
                    leg_map = joints_map.get(leg)
                    if not isinstance(leg_map, dict):
                        bad_joints.append(f"{leg}:missing")
                        continue
                    for j_name, rec in leg_map.items():
                        total_count += 1
                        qual = rec.get("quality") if isinstance(rec, dict) else None
                        val = rec.get("value_rad") if isinstance(rec, dict) else None
                        age = rec.get("age_us") if isinstance(rec, dict) else None
                        if (
                            qual == "VALID"
                            and is_finite_number(val)
                            and isinstance(age, int)
                            and 0 <= age <= MAX_SENSOR_AGE_US
                        ):
                            valid_count += 1
                        else:
                            bad_joints.append(f"{leg}.{j_name}(q={qual},age={age})")
                rep.check(
                    "All 12 servo feedback channels VALID and fresh",
                    total_count == 12 and valid_count == 12,
                    f"{valid_count}/{total_count} valid"
                    + (f"; bad={bad_joints}" if bad_joints else ""),
                )
            else:
                rep.check(
                    "feedback/get_snapshot contains 'joint' map",
                    False,
                    f"keys={list(fb_reply['data'].keys())}",
                )

        # 5. Stand-mode Odometry gating check
        rep.section("5. Stand-Mode Odometry Gating (odometry/get_snapshot & reset)")
        cur_status, _ = client.latest_status()
        floor_confirmed = bool(cur_status.get("floor_confirmed", False)) or (
            cur_status.get("state") in ("STATE_STANDING", "STATE_WALKING")
        )

        odom_reply = client.request("odometry", "get_snapshot", {})
        odom_ok = bool(odom_reply.get("accepted")) and isinstance(
            odom_reply.get("data"), dict
        )
        rep.check(
            "odometry/get_snapshot accepted",
            odom_ok,
            f"code={odom_reply.get('code')}",
        )
        if odom_ok:
            odata = odom_reply["data"]
            rep.info(
                f"odometry snapshot: frame={odata.get('frame')!r}, "
                f"quality={odata.get('quality')!r}, status={odata.get('status')!r}, "
                f"reset_epoch={odata.get('reset_epoch')!r}, pose={odata.get('pose')}"
            )
            rep.check(
                "Odometry frame is 'O'",
                odata.get("frame") == "O",
                f"frame={odata.get('frame')!r}",
            )
            if not floor_confirmed:
                rep.check(
                    "Odometry is UNAVAILABLE with null pose while off floor",
                    odata.get("quality") == "UNAVAILABLE" and odata.get("pose") is None,
                    f"quality={odata.get('quality')!r}, status={odata.get('status')!r}",
                )
                reset_reply = client.request("odometry", "reset", {})
                rep.check(
                    "odometry/reset rejected off floor with ODOM_NOT_ON_FLOOR",
                    not reset_reply.get("accepted")
                    and reset_reply.get("code") == "ODOM_NOT_ON_FLOOR",
                    f"accepted={reset_reply.get('accepted')}, code={reset_reply.get('code')!r}",
                )
            else:
                rep.info(
                    "Robot is already confirmed on floor; skipping off-floor rejection check."
                )

        if args.enable_luna:
            rep.section("6. TF-Luna Snapshot (luna/get_snapshot)")
            rep.check(
                "TF-Luna route registered in firmware",
                isinstance(services, list) and "luna/get_snapshot" in services,
                f"read_services={services}",
            )
            t0 = time.monotonic()
            luna_reply = client.request("luna", "get_snapshot", {})
            rtt_ms = (time.monotonic() - t0) * 1000.0
            luna_ok = bool(luna_reply.get("accepted")) and isinstance(
                luna_reply.get("data"), dict
            )
            rep.check(
                "luna/get_snapshot accepted",
                luna_ok,
                f"code={luna_reply.get('code')}, rtt={rtt_ms:.1f} ms",
            )
            if luna_ok:
                ldata = luna_reply["data"]
                qual = ldata.get("quality")
                age_us = ldata.get("age_us")
                pts = ldata.get("points_xy_m")
                n_pts = len(pts) if isinstance(pts, list) else -1
                rep.info(
                    f"luna snapshot: rtt={rtt_ms:.1f} ms, quality={qual!r}, "
                    f"status={ldata.get('status')!r}, age_us={age_us!r}, "
                    f"servo_angle_rad={ldata.get('servo_angle_rad')!r}, "
                    f"sweeping={ldata.get('sweeping')!r}, points={n_pts}"
                )
                rep.check(
                    "TF-Luna snapshot VALID and fresh (<= 250 ms)",
                    qual == "VALID"
                    and isinstance(age_us, int)
                    and not isinstance(age_us, bool)
                    and 0 <= age_us <= MAX_SENSOR_AGE_US,
                    f"quality={qual!r}, age_us={age_us!r}",
                )

    except KeyboardInterrupt:
        rep.warn("Aborted by operator (Ctrl+C).")
        return 130
    except Exception as exc:
        rep.check("Unhandled runtime exception", False, f"{type(exc).__name__}: {exc}")
    finally:
        client.close()
        rep.info("Serial link closed (PWM untouched).")

    return rep.summary()


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    return _run(args)


if __name__ == "__main__":
    sys.exit(main())
