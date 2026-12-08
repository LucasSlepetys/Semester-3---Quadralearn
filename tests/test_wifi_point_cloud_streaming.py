"""Black-box acceptance, unit, loopback, fault-tolerance, and decoupling tests
for the Wi-Fi UDP point-cloud streaming and PC visualization suite.
"""

from __future__ import annotations

import ast
import io
import json
import math
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from contextlib import redirect_stderr
from dataclasses import dataclass
from pathlib import Path

# Enforce headless Matplotlib backend before importing pyplot / visualize_points.
os.environ.setdefault("MPLBACKEND", "Agg")

import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from pc import pc_main
from pc.pc_wifi_receiver import PCWifiReceiver, ReceiverConfig
from pc.visualize_point_cloud import (
    TAG_BOUNDARY,
    TAG_OBSTACLE,
    PointCloudVisualizer,
    VisualizerConfig,
)
from rpi import rpi_main
from rpi.rpi_pc_comm.rpi_wifi_sender import RPiWifiSender, SenderConfig


@dataclass
class _SnapshotLike:
    """Minimal duck-typed MemorySnapshot object."""

    timestamp: float
    xy: np.ndarray
    tags: np.ndarray


def _reserve_ephemeral_udp_port() -> int:
    """Ask the OS for an available ephemeral localhost UDP port and release it."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def _extract_imported_modules(file_path: Path) -> set[str]:
    """Parse Python source with AST and return all imported module/root names."""
    tree = ast.parse(file_path.read_text(encoding="utf-8"), filename=str(file_path))
    names: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                names.add(alias.name)
                names.add(alias.name.split(".")[0])
        elif isinstance(node, ast.ImportFrom):
            if node.module:
                names.add(node.module)
                names.add(node.module.split(".")[0])
            for alias in node.names:
                names.add(alias.name)
    return names


class TestPointCloudVisualizer(unittest.TestCase):
    """Tests for pc.visualize_points.PointCloudVisualizer and VisualizerConfig."""

    def tearDown(self) -> None:
        # Ensure no stray figures remain open across tests.
        import matplotlib.pyplot as plt

        plt.close("all")

    def test_lifecycle_dict_and_snapshot_mapping_and_screen_transform(self) -> None:
        viz = PointCloudVisualizer(
            VisualizerConfig(max_range_m=0.8, title="Test Cloud")
        )
        self.assertFalse(viz.is_open())

        # No-op before start_visualization()
        viz.update_graph(
            {
                "timestamp": 1.0,
                "xy": np.array([[0.3, 0.2]]),
                "tags": np.array([TAG_OBSTACLE], dtype=np.int8),
            }
        )
        viz.pump_events()
        self.assertFalse(viz.is_open())

        viz.start_visualization()
        self.assertTrue(viz.is_open())
        first_fig = viz._fig
        # Idempotent start_visualization()
        viz.start_visualization()
        self.assertIs(viz._fig, first_fig)
        self.assertEqual(viz._ax.get_xlim(), (-0.8, 0.8))
        self.assertEqual(viz._ax.get_ylim(), (-0.8, 0.8))
        self.assertEqual(viz._ax.get_title(), "Test Cloud")

        # Update with dict: body [x, y] -> screen [-y, x]
        viz.update_graph(
            {
                "timestamp": 2.0,
                "xy": np.array(
                    [[0.4, 0.25], [0.5, -0.15], [0.1, 0.3]], dtype=np.float64
                ),
                "tags": np.array(
                    [TAG_OBSTACLE, TAG_BOUNDARY, TAG_OBSTACLE], dtype=np.int8
                ),
            }
        )
        obs_offsets = np.asarray(viz._obstacle_artist.get_offsets(), dtype=np.float64)
        bnd_offsets = np.asarray(viz._boundary_artist.get_offsets(), dtype=np.float64)
        np.testing.assert_allclose(obs_offsets, [[-0.25, 0.4], [-0.3, 0.1]])
        np.testing.assert_allclose(bnd_offsets, [[0.15, 0.5]])

        # None idle tick preserves existing offsets and pumps events safely
        viz.update_graph(None)
        viz.pump_events()
        obs_after_idle = np.asarray(
            viz._obstacle_artist.get_offsets(), dtype=np.float64
        )
        bnd_after_idle = np.asarray(
            viz._boundary_artist.get_offsets(), dtype=np.float64
        )
        np.testing.assert_allclose(obs_after_idle, [[-0.25, 0.4], [-0.3, 0.1]])
        np.testing.assert_allclose(bnd_after_idle, [[0.15, 0.5]])

        # Update with MemorySnapshot-style attribute object (and ObstacleMemory snapshot)
        memory = rpi_main.ObstacleMemory()
        snap = memory.update(
            t_now=5.0,
            lidar_points=[[0.2, -0.3, 5.0]],
            camera_points=[[0.6, 0.1]],
            camera_timestamp=5.0,
        )
        viz.update_graph(snap)
        np.testing.assert_allclose(
            np.asarray(viz._obstacle_artist.get_offsets(), dtype=np.float64),
            [[0.3, 0.2]],
        )
        np.testing.assert_allclose(
            np.asarray(viz._boundary_artist.get_offsets(), dtype=np.float64),
            [[-0.1, 0.6]],
        )

        # N = 0 empty arrays clear both artists cleanly
        viz.update_graph(
            _SnapshotLike(
                timestamp=6.0,
                xy=np.empty((0, 2), dtype=np.float64),
                tags=np.empty((0,), dtype=np.int8),
            )
        )
        self.assertEqual(np.asarray(viz._obstacle_artist.get_offsets()).shape, (0, 2))
        self.assertEqual(np.asarray(viz._boundary_artist.get_offsets()).shape, (0, 2))

        # Close and confirm subsequent updates / close are safe no-ops
        viz.close_visualizer()
        self.assertFalse(viz.is_open())
        viz.close_visualizer()
        viz.update_graph(snap)
        viz.pump_events()
        self.assertFalse(viz.is_open())

    def test_invalid_max_range_and_bad_shapes_rejected(self) -> None:
        for bad in (0.0, -0.5, float("nan"), float("inf"), float("-inf"), True, "0.8"):
            with self.subTest(max_range_m=bad), self.assertRaises(ValueError):
                PointCloudVisualizer(VisualizerConfig(max_range_m=bad))  # type: ignore[arg-type]

        viz = PointCloudVisualizer()
        viz.start_visualization()
        with self.assertRaises(ValueError):
            viz.update_graph({"xy": np.array([[0.1, 0.2, 0.3]]), "tags": np.array([0])})
        with self.assertRaises(ValueError):
            viz.update_graph({"xy": np.array([[0.1, 0.2]]), "tags": np.array([0, 1])})
        viz.close_visualizer()

    def test_pump_events_handles_canvas_teardown_gracefully(self) -> None:
        viz = PointCloudVisualizer()
        viz.start_visualization()
        self.assertTrue(viz.is_open())

        class _BrokenCanvas:
            def flush_events(self) -> None:
                raise RuntimeError("GUI window destroyed")

        viz._fig.canvas = _BrokenCanvas()
        viz.pump_events()
        self.assertFalse(viz.is_open())
        viz.close_visualizer()


class TestRPiWifiSenderAndPCWifiReceiver(unittest.TestCase):
    """Unit and localhost UDP loopback tests for RPiWifiSender and PCWifiReceiver."""

    def test_sender_nonblocking_json_rounding_and_error_handling(self) -> None:
        receiver = PCWifiReceiver(
            ReceiverConfig(bind_ip="127.0.0.1", port=0, timeout_s=0.2)
        )
        receiver.start()
        port = receiver.bound_port

        sender = RPiWifiSender(SenderConfig(pc_ip="127.0.0.1", port=port))
        try:
            # Sending before connect() returns False safely
            self.assertFalse(
                sender.send_point_cloud(
                    _SnapshotLike(
                        1.0, np.array([[0.1, 0.2]]), np.array([0], dtype=np.int8)
                    )
                )
            )
            sender.connect()
            self.assertIsNotNone(sender._sock)
            self.assertEqual(sender._sock.gettimeout(), 0.0)
            self.assertFalse(sender.send_point_cloud(None))

            # Verify raw JSON payload over loopback raw UDP socket:
            # compact separators, 4-decimal rounding, non-finite timestamp -> 0.0,
            # non-finite xy rows filtered out.
            raw_probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            raw_probe.bind(("127.0.0.1", 0))
            raw_probe.settimeout(0.5)
            probe_port = int(raw_probe.getsockname()[1])
            probe_sender = RPiWifiSender(
                SenderConfig(pc_ip="127.0.0.1", port=probe_port)
            )
            probe_sender.connect()
            snapshot = _SnapshotLike(
                timestamp=-math.inf,
                xy=np.array(
                    [
                        [0.123456, -0.987654],
                        [float("nan"), 0.2],
                        [0.3, float("inf")],
                        [0.5, 0.0],
                    ],
                    dtype=np.float64,
                ),
                tags=np.array(
                    [TAG_BOUNDARY, TAG_OBSTACLE, TAG_OBSTACLE, TAG_OBSTACLE],
                    dtype=np.int8,
                ),
            )
            try:
                self.assertTrue(probe_sender.send_point_cloud(snapshot))
                raw_bytes, _ = raw_probe.recvfrom(65535)
            finally:
                probe_sender.close()
                raw_probe.close()

            raw_text = raw_bytes.decode("utf-8")
            self.assertNotIn(" ", raw_text)
            self.assertNotIn("NaN", raw_text)
            self.assertNotIn("Infinity", raw_text)
            parsed = json.loads(raw_text)
            self.assertEqual(parsed["timestamp"], 0.0)
            self.assertEqual(parsed["xy"], [[0.1235, -0.9877], [0.5, 0.0]])
            self.assertEqual(parsed["tags"], [TAG_BOUNDARY, TAG_OBSTACLE])

            # Send same snapshot via sender -> receiver loopback and verify reconstruction
            self.assertTrue(sender.send_point_cloud(snapshot))
            decoded = receiver.receive_point_cloud()
            self.assertIsNotNone(decoded)
            assert decoded is not None
            self.assertEqual(decoded["timestamp"], 0.0)
            self.assertEqual(decoded["xy"].dtype, np.float64)
            self.assertEqual(decoded["tags"].dtype, np.int8)
            np.testing.assert_allclose(decoded["xy"], [[0.1235, -0.9877], [0.5, 0.0]])
            np.testing.assert_array_equal(decoded["tags"], [TAG_BOUNDARY, TAG_OBSTACLE])

            # OSError during sendto is silently ignored and returns False
            class _FailingSock:
                def sendto(self, _data: bytes, _addr: tuple[str, int]) -> int:
                    raise OSError("network unreachable")

                def close(self) -> None:
                    pass

            real_sock = sender._sock
            sender._sock = _FailingSock()  # type: ignore[assignment]
            try:
                self.assertFalse(
                    sender.send_point_cloud(
                        _SnapshotLike(
                            2.0, np.array([[0.2, 0.1]]), np.array([1], dtype=np.int8)
                        )
                    )
                )
            finally:
                sender._sock = real_sock

            # Sending to a closed port with no listener never raises or blocks
            unused_port = _reserve_ephemeral_udp_port()
            no_listener_sender = RPiWifiSender(
                SenderConfig(pc_ip="127.0.0.1", port=unused_port)
            )
            no_listener_sender.connect()
            try:
                for i in range(5):
                    no_listener_sender.send_point_cloud(
                        _SnapshotLike(
                            float(i),
                            np.array([[0.3, 0.0]]),
                            np.array([1], dtype=np.int8),
                        )
                    )
            finally:
                no_listener_sender.close()

            # Out-of-range port returns False cleanly instead of raising OverflowError
            for bad_port in (-1, 70000):
                bad_port_sender = RPiWifiSender(
                    SenderConfig(pc_ip="127.0.0.1", port=bad_port)
                )
                bad_port_sender.connect()
                try:
                    self.assertFalse(
                        bad_port_sender.send_point_cloud(
                            _SnapshotLike(
                                3.0,
                                np.array([[0.2, 0.1]]),
                                np.array([1], dtype=np.int8),
                            )
                        )
                    )
                finally:
                    bad_port_sender.close()
        finally:
            sender.close()
            sender.close()  # Idempotent
            receiver.close()
            receiver.close()  # Idempotent

    def test_receiver_timeout_draining_empty_snapshot_and_malformed_packets(
        self,
    ) -> None:
        receiver = PCWifiReceiver(
            ReceiverConfig(bind_ip="127.0.0.1", port=0, timeout_s=0.04)
        )
        self.assertIsNone(receiver.receive_point_cloud())
        receiver.start()
        port = receiver.bound_port

        sender = RPiWifiSender(SenderConfig(pc_ip="127.0.0.1", port=port))
        sender.connect()
        raw_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        try:
            # Timeout returns None
            self.assertIsNone(receiver.receive_point_cloud())

            # Draining multiple queued packets returns ONLY the latest valid snapshot
            for idx in range(5):
                ok = sender.send_point_cloud(
                    _SnapshotLike(
                        timestamp=10.0 + idx,
                        xy=np.array([[0.1 * (idx + 1), -0.05 * idx]], dtype=np.float64),
                        tags=np.array([TAG_OBSTACLE], dtype=np.int8),
                    )
                )
                self.assertTrue(ok)
            time.sleep(0.02)
            latest = receiver.receive_point_cloud()
            self.assertIsNotNone(latest)
            assert latest is not None
            self.assertEqual(latest["timestamp"], 14.0)
            np.testing.assert_allclose(latest["xy"], [[0.5, -0.2]])
            np.testing.assert_array_equal(latest["tags"], [TAG_OBSTACLE])
            # Queue is now empty
            self.assertIsNone(receiver.receive_point_cloud())

            # Empty snapshot reconstructs (0, 2) float64 xy and (0,) int8 tags
            self.assertTrue(
                sender.send_point_cloud(
                    _SnapshotLike(
                        timestamp=20.5,
                        xy=np.empty((0, 2), dtype=np.float64),
                        tags=np.empty((0,), dtype=np.int8),
                    )
                )
            )
            time.sleep(0.01)
            empty_pkt = receiver.receive_point_cloud()
            self.assertIsNotNone(empty_pkt)
            assert empty_pkt is not None
            self.assertEqual(empty_pkt["timestamp"], 20.5)
            self.assertEqual(empty_pkt["xy"].shape, (0, 2))
            self.assertEqual(empty_pkt["xy"].dtype, np.float64)
            self.assertEqual(empty_pkt["tags"].shape, (0,))
            self.assertEqual(empty_pkt["tags"].dtype, np.int8)

            # Malformed packets alone return None without crashing
            malformed_payloads = [
                b"\xff\xfe\xfd",
                b"{not json",
                b"[1, 2, 3]",
                json.dumps({"timestamp": 1.0, "xy": []}).encode(
                    "utf-8"
                ),  # missing tags
                json.dumps({"timestamp": True, "xy": [], "tags": []}).encode("utf-8"),
                b'{"timestamp": NaN, "xy": [], "tags": []}',
                b'{"timestamp": Infinity, "xy": [], "tags": []}',
                json.dumps({"timestamp": 1.0, "xy": [0.1, 0.2], "tags": [0]}).encode(
                    "utf-8"
                ),
                json.dumps(
                    {"timestamp": 1.0, "xy": [[0.1, 0.2, 0.3, 0.4]], "tags": [0]}
                ).encode("utf-8"),
                json.dumps({"timestamp": 1.0, "xy": [[True, 0.2]], "tags": [0]}).encode(
                    "utf-8"
                ),
                b'{"timestamp": 1.0, "xy": [[0.1, NaN]], "tags": [0]}',
                json.dumps(
                    {"timestamp": 1.0, "xy": [[0.1, 0.2]], "tags": [True]}
                ).encode("utf-8"),
                json.dumps(
                    {"timestamp": 1.0, "xy": [[0.1, 0.2]], "tags": [0, 1]}
                ).encode("utf-8"),
                json.dumps(
                    {"timestamp": 1.0, "xy": [[0.1, 0.2]], "tags": [1.5]}
                ).encode("utf-8"),
                json.dumps(
                    {"timestamp": 1.0, "xy": [[0.1, 0.2]], "tags": [200]}
                ).encode("utf-8"),
            ]
            for bad_bytes in malformed_payloads:
                raw_sock.sendto(bad_bytes, ("127.0.0.1", port))
            time.sleep(0.02)
            self.assertIsNone(receiver.receive_point_cloud())

            # Valid packet followed by trailing malformed packet -> still returns the valid packet
            self.assertTrue(
                sender.send_point_cloud(
                    _SnapshotLike(
                        timestamp=99.0,
                        xy=np.array([[0.33, 0.44]], dtype=np.float64),
                        tags=np.array([TAG_BOUNDARY], dtype=np.int8),
                    )
                )
            )
            raw_sock.sendto(
                b'{"timestamp": "bad", "xy": [[0.1, 0.2]], "tags": [0]}',
                ("127.0.0.1", port),
            )
            raw_sock.sendto(b"corrupt-json", ("127.0.0.1", port))
            time.sleep(0.02)
            recovered = receiver.receive_point_cloud()
            self.assertIsNotNone(recovered)
            assert recovered is not None
            self.assertEqual(recovered["timestamp"], 99.0)
            np.testing.assert_allclose(recovered["xy"], [[0.33, 0.44]])
            np.testing.assert_array_equal(recovered["tags"], [TAG_BOUNDARY])
        finally:
            raw_sock.close()
            sender.close()
            receiver.close()

    def test_receiver_200_packet_burst_drain_returns_only_latest(self) -> None:
        receiver = PCWifiReceiver(
            ReceiverConfig(bind_ip="127.0.0.1", port=0, timeout_s=0.1)
        )
        receiver.start()
        port = receiver.bound_port
        sender = RPiWifiSender(SenderConfig(pc_ip="127.0.0.1", port=port))
        sender.connect()
        try:
            for idx in range(200):
                ok = sender.send_point_cloud(
                    _SnapshotLike(
                        timestamp=1000.0 + idx,
                        xy=np.array([[0.001 * idx, 0.2]], dtype=np.float64),
                        tags=np.array([TAG_BOUNDARY], dtype=np.int8),
                    )
                )
                self.assertTrue(ok)
            time.sleep(0.05)
            latest = receiver.receive_point_cloud()
            self.assertIsNotNone(latest)
            assert latest is not None
            self.assertEqual(latest["timestamp"], 1199.0)
            np.testing.assert_allclose(latest["xy"], [[0.199, 0.2]])
            np.testing.assert_array_equal(latest["tags"], [TAG_BOUNDARY])
            self.assertIsNone(receiver.receive_point_cloud())
        finally:
            sender.close()
            receiver.close()


class TestRPiMainAdapterAndMock(unittest.TestCase):
    """Tests for rpi.rpi_main camera adapter, mock generator, and CLI arg parsing."""

    def test_adapt_camera_points(self) -> None:
        self.assertEqual(rpi_main.adapt_camera_points(None), (None, None))
        self.assertEqual(
            rpi_main.adapt_camera_points(np.empty((0, 4), dtype=np.float64)),
            (None, None),
        )
        self.assertEqual(rpi_main.adapt_camera_points([]), (None, None))

        raw = np.array(
            [
                [0.40, 0.10, float(TAG_BOUNDARY), 12.25],
                [0.45, -0.10, float(TAG_BOUNDARY), 12.50],
            ],
            dtype=np.float64,
        )
        pts, ts = rpi_main.adapt_camera_points(raw, t_now=99.0, stamp_on_arrival=False)
        self.assertIsNotNone(pts)
        assert pts is not None
        self.assertEqual(pts.shape, (2, 2))
        self.assertEqual(pts.dtype, np.float64)
        self.assertTrue(pts.flags["C_CONTIGUOUS"])
        np.testing.assert_allclose(pts, [[0.40, 0.10], [0.45, -0.10]])
        self.assertEqual(ts, 12.50)

        # stamp_on_arrival=True overrides column 3 with t_now
        pts_stamped, ts_stamped = rpi_main.adapt_camera_points(
            raw, t_now=99.0, stamp_on_arrival=True
        )
        assert pts_stamped is not None
        np.testing.assert_allclose(pts_stamped, [[0.40, 0.10], [0.45, -0.10]])
        self.assertEqual(ts_stamped, 99.0)

        # Non-finite timestamp -> (None, None)
        nan_ts = np.array([[0.4, 0.1, 1.0, float("nan")]], dtype=np.float64)
        self.assertEqual(rpi_main.adapt_camera_points(nan_ts), (None, None))
        inf_ts = np.array([[0.4, 0.1, 1.0, float("inf")]], dtype=np.float64)
        self.assertEqual(rpi_main.adapt_camera_points(inf_ts), (None, None))
        self.assertEqual(
            rpi_main.adapt_camera_points(
                raw, t_now=float("nan"), stamp_on_arrival=True
            ),
            (None, None),
        )

        # Invalid shapes raise ValueError
        for bad_shape in (np.zeros((2, 3)), np.zeros((4,)), np.zeros((2, 5))):
            with self.assertRaises(ValueError):
                rpi_main.adapt_camera_points(bad_shape)

    def test_generate_mock_camera_points_and_cli_parsing(self) -> None:
        for t in (0.0, 1.5, 4.2):
            pts = rpi_main.generate_mock_camera_points(t_now=100.0 + t, t_start=100.0)
            self.assertEqual(pts.ndim, 2)
            self.assertGreater(pts.shape[0], 0)
            self.assertEqual(pts.shape[1], 4)
            self.assertEqual(pts.dtype, np.float64)
            self.assertTrue(np.isfinite(pts).all())
            self.assertTrue(np.all(pts[:, 2] == float(TAG_BOUNDARY)))
            self.assertTrue(np.all(pts[:, 3] == 100.0 + t))
            ranges = np.hypot(pts[:, 0], pts[:, 1])
            self.assertTrue(np.all(ranges < 0.8))

        args = rpi_main.parse_args(
            [
                "--pc-ip",
                "192.168.1.50",
                "--port",
                "5010",
                "--hz",
                "20",
                "--mock",
                "--max-ticks",
                "3",
            ]
        )
        self.assertEqual(args.pc_ip, "192.168.1.50")
        self.assertEqual(args.port, 5010)
        self.assertEqual(args.hz, 20.0)
        self.assertTrue(args.mock)
        self.assertEqual(args.max_ticks, 3)

        with redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                rpi_main.parse_args(["--pc-ip", "127.0.0.1", "--hz", "0"])
            with self.assertRaises(SystemExit):
                rpi_main.parse_args(["--pc-ip", "127.0.0.1", "--max-ticks", "-1"])
            with self.assertRaises(SystemExit):
                rpi_main.parse_args(["--pc-ip", "127.0.0.1", "--port", "70000"])
            with self.assertRaises(SystemExit):
                rpi_main.parse_args(["--pc-ip", "127.0.0.1", "--port", "-1"])

        pc_args = pc_main.parse_args(
            [
                "--port",
                "5006",
                "--max-range",
                "1.2",
                "--bind-ip",
                "127.0.0.1",
                "--max-iterations",
                "5",
            ]
        )
        self.assertEqual(pc_args.port, 5006)
        self.assertEqual(pc_args.max_range, 1.2)
        self.assertEqual(pc_args.bind_ip, "127.0.0.1")
        self.assertEqual(pc_args.max_iterations, 5)
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            pc_main.parse_args(["--max-range", "0"])

    def test_obstacle_memory_4_5s_decay_over_streaming_pipeline(self) -> None:
        receiver = PCWifiReceiver(
            ReceiverConfig(bind_ip="127.0.0.1", port=0, timeout_s=0.1)
        )
        receiver.start()
        port = receiver.bound_port
        sender = RPiWifiSender(SenderConfig(pc_ip="127.0.0.1", port=port))
        sender.connect()
        memory = rpi_main.ObstacleMemory()
        try:
            raw = np.array([[0.45, -0.15, float(TAG_BOUNDARY), 10.0]], dtype=np.float64)
            cam_pts, cam_ts = rpi_main.adapt_camera_points(raw, t_now=10.0)
            snap_initial = memory.update(
                t_now=10.0, camera_points=cam_pts, camera_timestamp=cam_ts
            )
            self.assertTrue(sender.send_point_cloud(snap_initial))
            pkt_initial = receiver.receive_point_cloud()
            self.assertIsNotNone(pkt_initial)
            assert pkt_initial is not None
            np.testing.assert_allclose(pkt_initial["xy"], [[0.45, -0.15]])
            np.testing.assert_array_equal(pkt_initial["tags"], [TAG_BOUNDARY])

            # Still present just before 4.5 s decay window (age = 4.4 s)
            snap_before_decay = memory.update(t_now=14.4)
            self.assertTrue(sender.send_point_cloud(snap_before_decay))
            pkt_before = receiver.receive_point_cloud()
            self.assertIsNotNone(pkt_before)
            assert pkt_before is not None
            self.assertEqual(pkt_before["xy"].shape, (1, 2))

            # Decayed after 4.5 s window (age = 4.6 s > 4.5 s)
            snap_after_decay = memory.update(t_now=14.6)
            self.assertTrue(sender.send_point_cloud(snap_after_decay))
            pkt_after = receiver.receive_point_cloud()
            self.assertIsNotNone(pkt_after)
            assert pkt_after is not None
            self.assertEqual(pkt_after["xy"].shape, (0, 2))
            self.assertEqual(pkt_after["tags"].shape, (0,))
        finally:
            sender.close()
            receiver.close()


class TestEndToEndStartupAndFaultTolerance(unittest.TestCase):
    """Startup/shutdown and receiver-restart fault-tolerance checks."""

    def test_rpi_main_and_pc_main_run_cleanly(self) -> None:
        unused_port = _reserve_ephemeral_udp_port()
        rpi_main.run(
            pc_ip="127.0.0.1",
            port=unused_port,
            hz=100.0,
            mock=True,
            max_ticks=3,
        )
        pc_main.run(
            port=0,
            max_range=0.8,
            bind_ip="127.0.0.1",
            max_iterations=3,
        )

    def test_end_to_end_rpi_main_to_pc_main_streaming(self) -> None:
        port = _reserve_ephemeral_udp_port()
        rpi_errors: list[BaseException] = []

        def rpi_worker() -> None:
            try:
                rpi_main.run(
                    pc_ip="127.0.0.1",
                    port=port,
                    hz=60.0,
                    mock=True,
                    max_ticks=15,
                )
            except (
                OSError,
                RuntimeError,
                ValueError,
            ) as exc:  # pragma: no cover - asserted empty
                rpi_errors.append(exc)

        thread = threading.Thread(target=rpi_worker, daemon=True)
        thread.start()
        try:
            pc_main.run(
                port=port,
                max_range=0.8,
                bind_ip="127.0.0.1",
                max_iterations=8,
            )
        finally:
            thread.join(timeout=3.0)
        self.assertFalse(thread.is_alive())
        self.assertEqual(rpi_errors, [])

    def test_fault_tolerance_across_receiver_absence_close_and_restart(self) -> None:
        port = _reserve_ephemeral_udp_port()
        stop_event = threading.Event()
        sender_errors: list[BaseException] = []
        sent_ticks = 0

        def sender_worker() -> None:
            nonlocal sent_ticks
            memory = rpi_main.ObstacleMemory()
            sender = RPiWifiSender(SenderConfig(pc_ip="127.0.0.1", port=port))
            t_start = time.monotonic()
            try:
                sender.connect()
                while not stop_event.is_set():
                    t_now = time.monotonic()
                    raw = rpi_main.generate_mock_camera_points(t_now, t_start)
                    cam_pts, cam_ts = rpi_main.adapt_camera_points(raw, t_now=t_now)
                    snap = memory.update(
                        t_now=t_now,
                        camera_points=cam_pts,
                        camera_timestamp=cam_ts,
                    )
                    sender.send_point_cloud(snap)
                    sent_ticks += 1
                    time.sleep(0.015)
            except (
                OSError,
                RuntimeError,
                ValueError,
                TypeError,
            ) as exc:  # pragma: no cover - asserted empty
                sender_errors.append(exc)
            finally:
                sender.close()

        thread = threading.Thread(target=sender_worker, daemon=True)
        thread.start()
        try:
            # Phase 1: Sender runs with NO receiver listening
            time.sleep(0.08)
            self.assertEqual(sender_errors, [])
            self.assertGreaterEqual(sent_ticks, 2)

            # Phase 2: Start receiver #1 -> receives points immediately
            recv1 = PCWifiReceiver(
                ReceiverConfig(bind_ip="127.0.0.1", port=port, timeout_s=0.3)
            )
            recv1.start()
            try:
                pkt1 = recv1.receive_point_cloud()
                self.assertIsNotNone(pkt1)
                assert pkt1 is not None
                self.assertGreater(pkt1["xy"].shape[0], 0)
                self.assertTrue(np.all(pkt1["tags"] == TAG_BOUNDARY))
            finally:
                recv1.close()

            # Phase 3: Receiver closed -> sender keeps running cleanly
            ticks_at_close = sent_ticks
            time.sleep(0.08)
            self.assertEqual(sender_errors, [])
            self.assertGreater(sent_ticks, ticks_at_close)

            # Phase 4: Start receiver #2 on the SAME port -> resumes receiving immediately
            recv2 = PCWifiReceiver(
                ReceiverConfig(bind_ip="127.0.0.1", port=port, timeout_s=0.3)
            )
            recv2.start()
            try:
                pkt2 = recv2.receive_point_cloud()
                self.assertIsNotNone(pkt2)
                assert pkt2 is not None
                self.assertGreater(pkt2["xy"].shape[0], 0)
                self.assertGreater(pkt2["timestamp"], pkt1["timestamp"])
            finally:
                recv2.close()
        finally:
            stop_event.set()
            thread.join(timeout=2.0)
            self.assertFalse(thread.is_alive())
            self.assertEqual(sender_errors, [])


class TestStandaloneFlatFolderAndDecouplingConstraints(unittest.TestCase):
    """R4 flat-folder execution and AST dependency/decoupling constraints."""

    def test_flat_folder_rpi_execution(self) -> None:
        unused_port = _reserve_ephemeral_udp_port()
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp_path = Path(tmp_dir)
            for src in (
                REPO_ROOT / "rpi" / "point_memory" / "obstacle_memory.py",
                REPO_ROOT / "rpi" / "point_memory" / "types.py",
                REPO_ROOT / "rpi" / "rpi_pc_comm" / "rpi_wifi_sender.py",
                REPO_ROOT / "rpi" / "rpi_main.py",
            ):
                shutil.copy2(src, tmp_path / src.name)

            proc = subprocess.run(
                [
                    sys.executable,
                    "rpi_main.py",
                    "--pc-ip",
                    "127.0.0.1",
                    "--port",
                    str(unused_port),
                    "--hz",
                    "50",
                    "--mock",
                    "--max-ticks",
                    "2",
                ],
                cwd=tmp_path,
                capture_output=True,
                text=True,
                timeout=15,
                check=False,
            )
            self.assertEqual(
                proc.returncode,
                0,
                msg=f"Flat RPi execution failed.\nstdout:\n{proc.stdout}\nstderr:\n{proc.stderr}",
            )
            self.assertEqual(proc.stderr.strip(), "")

    def test_flat_folder_pc_execution(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp_path = Path(tmp_dir)
            for src in (
                REPO_ROOT / "pc" / "visualize_points.py",
                REPO_ROOT / "pc" / "pc_wifi_receiver.py",
                REPO_ROOT / "pc" / "pc_main.py",
            ):
                shutil.copy2(src, tmp_path / src.name)

            env = os.environ.copy()
            env["MPLBACKEND"] = "Agg"
            proc = subprocess.run(
                [
                    sys.executable,
                    "pc_main.py",
                    "--bind-ip",
                    "127.0.0.1",
                    "--port",
                    "0",
                    "--max-iterations",
                    "2",
                ],
                cwd=tmp_path,
                env=env,
                capture_output=True,
                text=True,
                timeout=15,
                check=False,
            )
            self.assertEqual(
                proc.returncode,
                0,
                msg=f"Flat PC execution failed.\nstdout:\n{proc.stdout}\nstderr:\n{proc.stderr}",
            )
            self.assertEqual(proc.stderr.strip(), "")

    def test_ast_dependency_and_decoupling_constraints(self) -> None:
        rpi_sender_imports = _extract_imported_modules(
            REPO_ROOT / "rpi" / "rpi_pc_comm" / "rpi_wifi_sender.py"
        )
        rpi_main_imports = _extract_imported_modules(REPO_ROOT / "rpi" / "rpi_main.py")
        viz_imports = _extract_imported_modules(
            REPO_ROOT / "pc" / "visualize_points.py"
        )
        pc_recv_imports = _extract_imported_modules(
            REPO_ROOT / "pc" / "pc_wifi_receiver.py"
        )

        # RPi modules must never import matplotlib
        self.assertNotIn("matplotlib", rpi_sender_imports)
        self.assertNotIn("matplotlib", rpi_main_imports)

        # visualize_points.py must have zero networking or ObstacleMemory imports
        self.assertNotIn("socket", viz_imports)
        self.assertNotIn("json", viz_imports)
        self.assertNotIn("obstacle_memory", viz_imports)
        self.assertNotIn("ObstacleMemory", viz_imports)

        # Sender & receiver must have zero matplotlib and zero ObstacleMemory imports
        for name in ("matplotlib", "obstacle_memory", "ObstacleMemory"):
            self.assertNotIn(name, rpi_sender_imports)
            self.assertNotIn(name, pc_recv_imports)


if __name__ == "__main__":
    unittest.main()
