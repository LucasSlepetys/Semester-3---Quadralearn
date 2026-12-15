from __future__ import annotations

import argparse
import math
import sys
import time
from typing import Any, TypeGuard


def is_finite_number(value: Any) -> TypeGuard[int | float]:
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
    )


def add_serial_args(parser: argparse.ArgumentParser) -> None:
    """Attach standard ESP32 serial arguments to a hardware test CLI."""
    parser.add_argument(
        "--port",
        type=str,
        default="/dev/serial0",
        help=(
            "ESP32 GPIO UART serial port (default: /dev/serial0; "
            "alternatives: /dev/ttyAMA0 or /dev/ttyUSB0 for USB-to-UART)."
        ),
    )
    parser.add_argument(
        "--baud",
        type=int,
        default=115200,
        help="UART baud rate (default: 115200).",
    )


def add_luna_arg(parser: argparse.ArgumentParser) -> None:
    """Attach opt-in TF-Luna LiDAR toggle (default: disabled)."""
    parser.add_argument(
        "--enable-luna",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="Enable TF-Luna LiDAR polling/sweeping (default: disabled).",
    )


def add_home_on_exit_arg(parser: argparse.ArgumentParser) -> None:
    """Attach opt-in locomotion/stop home-on-exit flag (default: pause in place)."""
    parser.add_argument(
        "--home-on-exit",
        action="store_true",
        default=False,
        help="Send locomotion/stop to restore home stance on exit instead of pausing in place.",
    )


def prompt_enter(message: str) -> None:
    """Block until the operator presses Enter (Ctrl+C raises KeyboardInterrupt)."""
    input(f"\n>>> {message}\n    [Press Enter to continue, or Ctrl+C to abort]: ")


class TestReporter:
    """Minimal console reporter for staged hardware bring-up scripts."""

    def __init__(self, title: str) -> None:
        self.title = title
        self.passed = 0
        self.failed = 0
        print("=" * 68)
        print(f"HW TEST: {title}")
        print("=" * 68)

    def section(self, name: str) -> None:
        print(f"\n--- {name} ---")

    def info(self, message: str) -> None:
        print(f"[INFO] {message}")

    def warn(self, message: str) -> None:
        print(f"[WARN] {message}")

    def check(self, name: str, condition: bool, detail: str = "") -> bool:
        if condition:
            self.passed += 1
            suffix = f" ({detail})" if detail else ""
            print(f"[PASS] {name}{suffix}")
            return True
        self.failed += 1
        suffix = f": {detail}" if detail else ""
        print(f"[FAIL] {name}{suffix}")
        return False

    def summary(self) -> int:
        print("\n" + "=" * 68)
        status = "PASS" if self.failed == 0 else "FAIL"
        print(
            f"RESULT [{status}]: {self.title} "
            f"({self.passed} passed, {self.failed} failed)"
        )
        print("=" * 68)
        return 0 if self.failed == 0 else 1


def safe_disable_pwm(
    client: Any,
    reporter: TestReporter,
    *,
    prompt_operator: bool = True,
) -> None:
    """Prompt the operator to support the robot, then disable servo PWM hold."""
    if prompt_operator and sys.stdin.isatty():
        try:
            prompt_enter(
                "Support the robot so it will not drop when servo PWM is disabled"
            )
        except KeyboardInterrupt:
            reporter.warn(
                "Second Ctrl+C received; closing link WITHOUT sending disable_pwm."
            )
            return

    try:
        reply = client.disable_pwm()
        if reply.get("accepted"):
            reporter.info(f"PWM disabled ({reply.get('code')}).")
        else:
            reporter.warn(f"disable_pwm rejected: code={reply.get('code')!r}")
    except Exception as exc:
        reporter.warn(f"Could not send disable_pwm: {exc}")


_SETTLED_STATES = (
    "STATE_STANDING",
    "STATE_DISABLED",
    "STATE_IDLE",
    "STATE_WAITING_FOR_FLOOR",
    "STATE_FAULT_HOLD",
)


def _is_pause_landed(status: dict[str, Any]) -> bool:
    state = status.get("state")
    req = status.get("requested_motion")
    if state == "STATE_WALKING" and isinstance(req, dict):
        fwd = req.get("forward_m_s")
        yaw = req.get("yaw_rate_rad_s")
        if (is_finite_number(fwd) and fwd != 0.0) or (
            is_finite_number(yaw) and yaw != 0.0
        ):
            return False
    if state in _SETTLED_STATES or status.get("start_active") is False:
        return True
    legs = status.get("leg")
    leg_iter = (
        legs.values()
        if isinstance(legs, dict) and len(legs) == 4
        else (legs if isinstance(legs, list) and len(legs) == 4 else None)
    )
    return leg_iter is not None and all(
        isinstance(leg, dict) and leg.get("phase") in ("STANCE", "PHASE_STANCE")
        for leg in leg_iter
    )


def safe_pause_in_place_client(
    client: Any,
    reporter: TestReporter,
    *,
    wait_landing: bool = True,
    timeout_s: float = 2.0,
) -> tuple[bool, str]:
    """Zero motion via RobotClient and wait for landing without sending stop/disable_pwm."""
    try:
        reply = client.set_motion(0.0, 0.0)
        code = str(reply.get("code", "UNKNOWN"))
        if not reply.get("accepted"):
            reporter.warn(f"set_motion(0, 0) rejected: code={code!r}")
            return (False, code)
        if not wait_landing:
            reporter.info("Paused in place (PAUSED_IN_PLACE).")
            return (True, "PAUSED_IN_PLACE")
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        while True:
            status, _ = client.latest_status()
            if isinstance(status, dict) and _is_pause_landed(status):
                reporter.info("Paused in place (PAUSED_IN_PLACE).")
                return (True, "PAUSED_IN_PLACE")
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                reporter.warn("Pause sent; landing wait timed out (PAUSE_SENT_LANDING_TIMEOUT).")
                return (True, "PAUSE_SENT_LANDING_TIMEOUT")
            time.sleep(min(0.02, remaining))
    except KeyboardInterrupt:
        reporter.warn("Second Ctrl+C during pause-in-place; continuing teardown.")
        return (False, "INTERRUPTED")
    except Exception as exc:
        reporter.warn(f"pause-in-place failed: {exc}")
        return (False, str(exc))


def safe_stop_motion_interface(
    esp: Any,
    reporter: TestReporter,
    *,
    walking: bool,
    home_on_exit: bool = False,
    luna_active: bool = False,
) -> None:
    """Stop or pause Esp32Interface walking and stop optional TF-Luna sweep safely."""
    if walking:
        try:
            if home_on_exit:
                ok, code = esp.request_stop(wait=True, timeout_s=15.0)
                reporter.info(f"request_stop -> accepted={ok}, code={code}")
            else:
                ok, code = esp.request_pause_in_place(wait_landing=True, timeout_s=2.0)
                reporter.info(f"request_pause_in_place -> accepted={ok}, code={code}")
        except KeyboardInterrupt:
            reporter.warn("Second Ctrl+C during motion teardown; continuing.")
        except Exception as exc:
            reporter.warn(f"Motion teardown failed: {exc}")
    if luna_active and esp.is_healthy:
        try:
            ok, code = esp.request_luna_stop_sweep()
            reporter.info(f"request_luna_stop_sweep -> accepted={ok}, code={code}")
        except KeyboardInterrupt:
            reporter.warn("Second Ctrl+C during luna stop_sweep; continuing.")
        except Exception as exc:
            reporter.warn(f"request_luna_stop_sweep failed during teardown: {exc}")


def prompt_enter_to_disable_pwm(
    target: Any,
    reporter: TestReporter,
    *,
    pwm_active: bool,
) -> bool:
    """Prompt once for bare Enter to disable PWM; return True if PWM was disabled."""
    if not pwm_active:
        return False
    if not sys.stdin.isatty():
        reporter.info("Non-interactive stdin: keeping PWM ON on exit.")
        return False
    try:
        raw = input(
            "Robot paused in place (PWM still ON). Place robot on stand and press "
            "[Enter] to disable PWM (or press Ctrl+C / type 'n' to exit keeping PWM ON): "
        )
    except (KeyboardInterrupt, EOFError):
        reporter.warn("Keeping PWM ON on exit.")
        return False
    if raw.strip() != "":
        reporter.info("Keeping PWM ON on exit.")
        return False
    try:
        if hasattr(target, "request_disable_pwm"):
            ok, code = target.request_disable_pwm()
            if ok:
                reporter.info(f"PWM disabled ({code}).")
                return True
            reporter.warn(f"request_disable_pwm rejected: code={code!r}")
            return False
        reply = target.disable_pwm()
        if reply.get("accepted"):
            reporter.info(f"PWM disabled ({reply.get('code')}).")
            return True
        reporter.warn(f"disable_pwm rejected: code={reply.get('code')!r}")
        return False
    except KeyboardInterrupt:
        reporter.warn("Second Ctrl+C during disable_pwm; keeping link teardown moving.")
        return False
    except Exception as exc:
        reporter.warn(f"Could not send disable_pwm: {exc}")
        return False
