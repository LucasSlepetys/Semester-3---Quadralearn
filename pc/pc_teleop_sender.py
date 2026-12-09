"""PC-to-RPi keyboard teleoperation UDP sender.

Usage:
    python -m pc.pc_teleop_sender --rpi-ip <RPI-IP> [--port 5006] [--hz 20]
"""

from __future__ import annotations

import argparse
import json
import math
import socket
import sys
import threading
import time
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from typing import Any

__all__ = [
    "ALLOWED_TELEOP_KEYS",
    "PCTeleopSender",
    "TeleopSenderConfig",
    "main",
    "parse_args",
    "run",
]

ALLOWED_TELEOP_KEYS: frozenset[str] = frozenset(
    {
        "w",  # forward
        "s",  # backward
        "a",  # turn left (CCW)
        "d",  # turn right (CW)
        "q",  # sideways left
        "e",  # sideways right
        "i",  # pitch up
        "k",  # pitch down
        "j",  # roll left
        "l",  # roll right
        "r",  # height up
        "f",  # height down
        "c",  # reset posture to neutral
    }
)


@dataclass
class TeleopSenderConfig:
    """Configuration for the PC-to-RPi UDP teleoperation sender."""

    rpi_ip: str
    port: int = 5006
    hz: float = 20.0

    def __post_init__(self) -> None:
        if not isinstance(self.rpi_ip, str) or not self.rpi_ip.strip():
            raise ValueError(f"rpi_ip must be a non-empty string, got {self.rpi_ip!r}")
        self.rpi_ip = self.rpi_ip.strip()

        if isinstance(self.port, bool) or not isinstance(self.port, int):
            raise TypeError(f"port must be an int, got {self.port!r}")
        if not (1 <= self.port <= 65535):
            raise ValueError(f"port must be between 1 and 65535, got {self.port!r}")

        if isinstance(self.hz, bool) or not isinstance(self.hz, (int, float)):
            raise TypeError(f"hz must be a finite float > 0, got {self.hz!r}")
        hz_val = float(self.hz)
        if not math.isfinite(hz_val) or hz_val <= 0.0:
            raise ValueError(f"hz must be finite and > 0, got {self.hz!r}")
        self.hz = hz_val


class PCTeleopSender:
    """Sends held teleop keyboard states to the RPi over non-blocking UDP.

    Pure Python stdlib implementation so unit tests require no keyboard or GUI.
    """

    def __init__(self, config: TeleopSenderConfig) -> None:
        self.config = config
        self._sock: socket.socket | None = None

    def connect(self) -> None:
        """Create and configure the non-blocking UDP socket."""
        if self._sock is not None:
            self.close()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setblocking(False)
        self._sock = sock

    def send_keys(self, keys: Iterable[str]) -> bool:
        """Filter keys to ALLOWED_TELEOP_KEYS and send one UTF-8 JSON UDP datagram."""
        if self._sock is None:
            return False

        try:
            filtered: set[str] = set()
            for key in keys:
                if isinstance(key, str):
                    lowered = key.lower()
                    if lowered in ALLOWED_TELEOP_KEYS:
                        filtered.add(lowered)

            payload_bytes = json.dumps(
                {"keys": sorted(filtered)},
                separators=(",", ":"),
                allow_nan=False,
            ).encode("utf-8")
            self._sock.sendto(
                payload_bytes, (self.config.rpi_ip, int(self.config.port))
            )
            return True
        except (OSError, TypeError, ValueError):
            return False

    def close(self) -> None:
        """Close the UDP socket cleanly (idempotent)."""
        sock = self._sock
        self._sock = None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    def __enter__(self) -> PCTeleopSender:
        self.connect()
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    """Parse command-line arguments for the PC teleop sender CLI."""
    parser = argparse.ArgumentParser(
        description="Capture held keyboard keys on the PC and stream teleop packets to the RPi over UDP."
    )
    parser.add_argument(
        "--rpi-ip", type=str, required=True, help="Target Raspberry Pi IPv4 address."
    )
    parser.add_argument(
        "--port", type=int, default=5006, help="Target UDP port (default: 5006)."
    )
    parser.add_argument(
        "--hz",
        type=float,
        default=20.0,
        help="Transmit frequency in Hz (default: 20.0).",
    )
    args = parser.parse_args(argv)
    args.rpi_ip = args.rpi_ip.strip()
    if not args.rpi_ip:
        parser.error("--rpi-ip must not be empty")
    if not (1 <= args.port <= 65535):
        parser.error("--port must be between 1 and 65535")
    if not math.isfinite(args.hz) or args.hz <= 0.0:
        parser.error("--hz must be finite and > 0")
    return args


def _extract_char(key: Any) -> str | None:
    char = getattr(key, "char", None)
    if isinstance(char, str) and len(char) == 1:
        lowered = char.lower()
        if lowered in ALLOWED_TELEOP_KEYS:
            return lowered
    return None


def run(rpi_ip: str, port: int = 5006, hz: float = 20.0) -> None:
    """Run the interactive PC keyboard listener and fixed-rate UDP sender loop."""
    try:
        from pynput import keyboard  # type: ignore[import-not-found]
    except ImportError:
        print(
            "Error: 'pynput' is required for interactive keyboard teleop. "
            "Install it with: pip install pynput",
            file=sys.stderr,
        )
        raise SystemExit(1)

    config = TeleopSenderConfig(rpi_ip=rpi_ip, port=port, hz=hz)
    period_s = 1.0 / config.hz

    held_keys: set[str] = set()
    lock = threading.Lock()
    stop_event = threading.Event()

    def _on_press(key: Any) -> None:
        if key == keyboard.Key.esc:
            stop_event.set()
            return
        ch = _extract_char(key)
        if ch is not None:
            with lock:
                held_keys.add(ch)

    def _on_release(key: Any) -> None:
        ch = _extract_char(key)
        if ch is not None:
            with lock:
                held_keys.discard(ch)

    sender = PCTeleopSender(config)
    listener = keyboard.Listener(on_press=_on_press, on_release=_on_release)

    try:
        sender.connect()
        listener.start()
        while not stop_event.is_set():
            t_start = time.monotonic()
            with lock:
                snapshot = frozenset(held_keys)
            sender.send_keys(snapshot)
            sleep_s = max(0.0, period_s - (time.monotonic() - t_start))
            if sleep_s > 0.0:
                stop_event.wait(timeout=sleep_s)
    except KeyboardInterrupt:
        pass
    finally:
        # Send one empty key snapshot on clean exit so the robot stops promptly.
        sender.send_keys(())
        listener.stop()
        sender.close()


def main(argv: Sequence[str] | None = None) -> None:
    """CLI entry point."""
    try:
        args = parse_args(argv)
        run(rpi_ip=args.rpi_ip, port=args.port, hz=args.hz)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
