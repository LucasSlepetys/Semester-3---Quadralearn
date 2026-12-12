from __future__ import annotations

import ast
import json
import socket
import time
import unittest
from pathlib import Path

from pc import teleop_sender
from pc.teleop_sender import PCTeleopSender, TeleopSenderConfig
from rpi.pc_comm.teleop_receiver import (
    ALLOWED_TELEOP_KEYS,
    RPiTeleopReceiver,
    TeleopReceiverConfig,
)


def _poll_until_received(
    receiver: RPiTeleopReceiver, timeout_s: float = 0.25
) -> frozenset[str] | None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        keys = receiver.receive_latest()
        if keys is not None:
            return keys
        time.sleep(0.002)
    return None


class TestTeleopComm(unittest.TestCase):
    def test_allowed_keys_parity_and_pure_stdlib_sender(self) -> None:
        self.assertEqual(ALLOWED_TELEOP_KEYS, frozenset({"w", "s", "a", "d"}))
        self.assertEqual(teleop_sender.ALLOWED_TELEOP_KEYS, ALLOWED_TELEOP_KEYS)

        sender_path = Path(teleop_sender.__file__).resolve()
        tree = ast.parse(sender_path.read_text(encoding="utf-8"))
        top_level_imports: set[str] = set()
        for node in tree.body:
            if isinstance(node, ast.Import):
                for alias in node.names:
                    top_level_imports.add(alias.name.split(".")[0])
            elif isinstance(node, ast.ImportFrom) and node.module is not None:
                top_level_imports.add(node.module.split(".")[0])

        self.assertNotIn("numpy", top_level_imports)
        self.assertNotIn("rpi", top_level_imports)
        self.assertNotIn("pynput", top_level_imports)

    def test_loopback_valid_keys_filtering_and_empty_release(self) -> None:
        receiver = RPiTeleopReceiver(TeleopReceiverConfig(bind_ip="127.0.0.1", port=0))
        receiver.start()
        self.addCleanup(receiver.close)

        port = receiver.bound_port
        self.assertIsNotNone(port)
        assert port is not None

        # Idempotent start keeps the same OS-assigned port.
        receiver.start()
        self.assertEqual(receiver.bound_port, port)

        # Empty queue returns None without blocking.
        self.assertIsNone(receiver.receive_latest())

        sender = PCTeleopSender(TeleopSenderConfig(rpi_ip="127.0.0.1", port=port))
        self.assertFalse(sender.send_keys(["w"]))  # Not connected yet.
        sender.connect()
        self.addCleanup(sender.close)

        self.assertTrue(
            sender.send_keys(
                ["W", "a", "q", "e", "i", "k", "j", "l", "r", "f", "c", "z", "1", "space"]
            )
        )
        received = _poll_until_received(receiver)
        self.assertEqual(received, frozenset({"w", "a"}))

        # Empty key list represents key release -> frozenset() (not None).
        self.assertTrue(sender.send_keys([]))
        released = _poll_until_received(receiver)
        self.assertEqual(released, frozenset())

    def test_malformed_and_oversized_packets_dropped_and_drains_to_newest(self) -> None:
        receiver = RPiTeleopReceiver(
            TeleopReceiverConfig(bind_ip="127.0.0.1", port=0, max_packet_bytes=64)
        )
        receiver.start()
        self.addCleanup(receiver.close)
        port = receiver.bound_port
        assert port is not None

        raw_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(raw_sock.close)
        dest = ("127.0.0.1", port)

        # Queue multiple packets: valid old -> invalid -> oversized -> valid newest -> invalid trailing.
        packets = [
            json.dumps({"keys": ["w"]}).encode("utf-8"),
            b"not-json-at-all",
            b"\xff\xfe\xfd",
            json.dumps(["w"]).encode("utf-8"),
            json.dumps({"other": ["w"]}).encode("utf-8"),
            json.dumps({"keys": "w"}).encode("utf-8"),
            json.dumps({"keys": ["w", 123]}).encode("utf-8"),
            json.dumps({"keys": ["w"], "pad": "x" * 100}).encode("utf-8"),
            json.dumps({"keys": ["S", "D", "q", "e", "i", "c", "unknown"]}).encode(
                "utf-8"
            ),
            json.dumps({"keys": [None]}).encode("utf-8"),
        ]
        for pkt in packets:
            raw_sock.sendto(pkt, dest)

        time.sleep(0.02)
        latest = receiver.receive_latest()
        self.assertEqual(latest, frozenset({"s", "d"}))
        # Queue is now completely drained.
        self.assertIsNone(receiver.receive_latest())

    def test_closed_receiver_returns_none(self) -> None:
        receiver = RPiTeleopReceiver(TeleopReceiverConfig(bind_ip="127.0.0.1", port=0))
        self.assertIsNone(receiver.receive_latest())
        with receiver:
            self.assertIsNotNone(receiver.bound_port)
        self.assertIsNone(receiver.bound_port)
        self.assertIsNone(receiver.receive_latest())

    def test_sender_parse_args_and_config_validation(self) -> None:
        args = teleop_sender.parse_args(
            ["--rpi-ip", "192.168.1.42", "--port", "5010", "--hz", "25"]
        )
        self.assertEqual(args.rpi_ip, "192.168.1.42")
        self.assertEqual(args.port, 5010)
        self.assertAlmostEqual(args.hz, 25.0)

        with self.assertRaises(ValueError):
            TeleopSenderConfig(rpi_ip="   ")
        with self.assertRaises(ValueError):
            TeleopSenderConfig(rpi_ip="127.0.0.1", port=0)
        with self.assertRaises(ValueError):
            TeleopSenderConfig(rpi_ip="127.0.0.1", hz=0.0)
        with self.assertRaises(ValueError):
            TeleopReceiverConfig(bind_ip="")
        with self.assertRaises(ValueError):
            TeleopReceiverConfig(max_packet_bytes=0)


if __name__ == "__main__":
    unittest.main()
