from __future__ import annotations

import argparse
import math
import sys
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
