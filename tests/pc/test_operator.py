from __future__ import annotations

import ast
import json
import math
from pathlib import Path
import sys
import threading
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

import matplotlib

matplotlib.use("Agg")

from pc import main as pc_main
from pc import operator as pc_operator
from pc import point_cloud_visualizer as pc_viz
from pc import teleop_sender as pc_teleop_sender
from pc.operator import OperatorClient, format_status, parse_command
from pc.point_cloud_visualizer import PointCloudVisualizer, VisualizerConfig


class TestPCOperatorAndMain(unittest.TestCase):
    def test_pc_import_isolation(self) -> None:
        self.assertIsNotNone(pc_main)
        self.assertIsNotNone(pc_operator)
        self.assertIsNotNone(pc_teleop_sender)
        self.assertIsNotNone(pc_viz)
        self.assertNotIn("rpi", sys.modules)

        pc_dir = Path(pc_main.__file__).resolve().parent
        for py_file in sorted(pc_dir.glob("*.py")):
            tree = ast.parse(py_file.read_text(encoding="utf-8"))
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        self.assertNotEqual(
                            alias.name.split(".")[0], "rpi", f"{py_file} imports rpi"
                        )
                elif isinstance(node, ast.ImportFrom) and node.module is not None:
                    self.assertNotEqual(
                        node.module.split(".")[0], "rpi", f"{py_file} imports rpi"
                    )

    def test_parse_command(self) -> None:
        self.assertIsNone(parse_command("   "))
        for line, expected in (
            ("status", ("get_status", {})),
            ("prepare", ("prepare", {})),
            ("floor", ("confirm_on_floor", {})),
            ("start", ("start", {})),
            ("pause", ("pause", {})),
            ("stop", ("home_stop", {})),
            ("gait crawl", ("select_gait", {"gait": "crawl"})),
            ("gait TROT", ("select_gait", {"gait": "trot"})),
            ("gait trot 25", ("select_gait", {"gait": "trot", "percent": 25})),
            ("home", ("home_stop", {})),
            ("disable_pwm", ("disable_pwm", {})),
            ("odom_reset", ("odom_reset", {})),
            ("auto phase2 yaw=off", ("start_autonomous", {"avoidance_mode": "phase2", "yaw_comp": False})),
            ("demo r1 stand=5", ("run_routine", {"name": "r1", "stand_s": 5.0})),
            ("luna start", ("luna_start_sweep", {})),
            ("luna stop", ("luna_stop_sweep", {})),
        ):
            self.assertEqual(parse_command(line), expected)

        for bad in ("gait", "gait walk", "gait trot 0", "gait trot 101", "gait crawl 25"):
            with self.assertRaises(ValueError):
                parse_command(bad)
        cmd, params = parse_command("goal dist=0.5 deg=90 time=10 odom=on") or ("", {})
        self.assertEqual(cmd, "start_manual_goal")
        self.assertAlmostEqual(params["distance_m"], 0.5)
        self.assertAlmostEqual(params["angle_rad"], math.radians(90.0))
        self.assertAlmostEqual(params["duration_s"], 10.0)
        self.assertTrue(params["use_odometry"])

        lcmd, lparams = parse_command("luna angle 30") or ("", {})
        self.assertEqual(lcmd, "luna_set_angle")
        self.assertAlmostEqual(lparams["angle_rad"], math.radians(30.0))

        for bad in ("unknown", "status extra", "auto phase9", "goal dist=nan", "demo r9", "luna angle"):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                parse_command(bad)

    def test_operator_client_http_round_trip(self) -> None:
        received: list[dict[str, Any]] = []
        status_doc = {
            "state": "IDLE", "event": "IDLE", "nav_state": None, "message": "System idle",
            "esp32": {"connected": True, "healthy": True, "locomotion_state": "STATE_STANDING", "prepared": True, "floor_confirmed": True, "start_active": False, "ready_for_start": True, "pwm_state": "PWM_ENABLED", "last_error": None},
            "sensors": {"imu": True, "odom": True, "camera": True, "luna": False},
            "odom": {"x": 0.1, "y": -0.2, "yaw": math.radians(15.0)},
            "config": {"avoidance_mode": "phase1", "yaw_comp": True, "enable_luna": False, "dry_run": False},
        }

        class _Handler(BaseHTTPRequestHandler):
            def log_message(self, format: str, *args: Any) -> None:
                return

            def do_GET(self) -> None:
                raw = json.dumps(status_doc).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)

            def do_POST(self) -> None:
                body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", "0"))).decode("utf-8"))
                received.append(body)
                raw = json.dumps({"ok": True, "code": "OK", "message": "paused", "status": status_doc}).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)

        srv = ThreadingHTTPServer(("127.0.0.1", 0), _Handler)
        t = threading.Thread(target=srv.serve_forever, daemon=True)
        t.start()
        self.addCleanup(lambda: (srv.shutdown(), srv.server_close(), t.join(timeout=2.0)))
        port = int(srv.server_address[1])

        client = OperatorClient("127.0.0.1", port)
        st = client.get_status()
        self.assertEqual(st["state"], "IDLE")
        self.assertEqual(len(format_status(st).splitlines()), 3)

        rep = client.send("pause")
        self.assertTrue(rep["ok"])
        self.assertEqual(received[-1], {"cmd": "pause", "params": {}})

        # Closed server returns COMM_ERROR without raising.
        srv.shutdown()
        srv.server_close()
        err = client.send("pause", timeout_s=0.3)
        self.assertFalse(err["ok"])
        self.assertEqual(err["code"], "COMM_ERROR")

    def test_pc_main_parse_args(self) -> None:
        d = pc_main.parse_args([])
        self.assertTrue(d.telemetry)
        self.assertFalse(d.teleop)
        self.assertFalse(d.operator)
        self.assertEqual(d.rpi_ip, pc_main.DEFAULT_RPI_IP)

        t_args = pc_main.parse_args(["--teleop", "--operator", "--rpi-ip", "10.0.0.5"])
        self.assertTrue(t_args.teleop)
        self.assertTrue(t_args.operator)
        self.assertEqual(t_args.rpi_ip, "10.0.0.5")

        with self.assertRaises(SystemExit):
            pc_main.parse_args(["--no-telemetry", "--no-teleop", "--no-operator"])

    def test_format_status_nav_debug_rendering_and_backwards_compat(self) -> None:
        base_status: dict[str, Any] = {
            "state": "IDLE",
            "event": "IDLE",
            "nav_state": None,
            "message": "System idle",
            "esp32": {},
            "sensors": {},
            "odom": None,
            "config": {},
        }
        # Missing nav_debug -> 3 lines.
        self.assertEqual(len(format_status(base_status).splitlines()), 3)

        # IDLE with nav_debug present and no fault_reason -> concise 3 lines.
        idle_with_dbg = {
            **base_status,
            "nav_debug": {
                "state": "INACTIVE",
                "motion_phase": "DRIVING",
                "min_front_dist_m": None,
                "r_hard_m": 0.31,
                "blocked_in_approach": False,
                "goal_dist_m": None,
                "goal_yaw_deg": None,
                "in_blind_zone": False,
                "obs_count": 0,
                "bnd_count": 0,
                "last_cmd_fwd_m_s": 0.0,
                "last_cmd_turn_rad_s": 0.0,
                "fault_reason": None,
            },
        }
        self.assertEqual(len(format_status(idle_with_dbg).splitlines()), 3)

        # AUTONOMOUS_SEARCH in APPROACH -> 4 lines with full NavDbg fields.
        auto_status = {
            **base_status,
            "state": "AUTONOMOUS_SEARCH",
            "event": "RUNNING",
            "nav_state": "APPROACH",
            "nav_debug": {
                "state": "APPROACH",
                "motion_phase": "DRIVING",
                "min_front_dist_m": 0.28,
                "r_hard_m": 0.31,
                "blocked_in_approach": True,
                "goal_dist_m": 0.50,
                "goal_yaw_deg": 2.5,
                "in_blind_zone": False,
                "obs_count": 3,
                "bnd_count": 7,
                "last_cmd_fwd_m_s": 0.0,
                "last_cmd_turn_rad_s": 0.0,
                "fault_reason": None,
            },
        }
        out_auto = format_status(auto_status)
        lines_auto = out_auto.splitlines()
        self.assertEqual(len(lines_auto), 4)
        self.assertIn("NavDbg:", lines_auto[3])
        self.assertIn("phase=DRIVING", lines_auto[3])
        self.assertIn("front=0.28m/0.31m", lines_auto[3])
        self.assertIn("blocked=True", lines_auto[3])
        self.assertIn("goal=0.50m/+2.5deg", lines_auto[3])
        self.assertIn("blind=False", lines_auto[3])
        self.assertIn("pts=3/7", lines_auto[3])
        self.assertIn("cmd=(+0.000,+0.000)", lines_auto[3])
        self.assertNotIn("fault=", lines_auto[3])

        # Fault reason present -> 4 lines even outside AUTONOMOUS_SEARCH, handles None distances.
        fault_status = {
            **base_status,
            "state": "FAULT_STOP",
            "event": "FAULT",
            "nav_debug": {
                "motion_phase": "DRIVING",
                "min_front_dist_m": None,
                "r_hard_m": 0.31,
                "blocked_in_approach": False,
                "goal_dist_m": None,
                "goal_yaw_deg": None,
                "in_blind_zone": False,
                "obs_count": 0,
                "bnd_count": 0,
                "last_cmd_fwd_m_s": 0.0,
                "last_cmd_turn_rad_s": 0.0,
                "fault_reason": "camera stale (1.12s > 1.00s)",
            },
        }
        lines_fault = format_status(fault_status).splitlines()
        self.assertEqual(len(lines_fault), 4)
        self.assertIn("front=inf/0.31m", lines_fault[3])
        self.assertIn("goal=--", lines_fault[3])
        self.assertIn("fault=camera stale (1.12s > 1.00s)", lines_fault[3])

    def test_visualizer_zorder_and_hard_stop_box(self) -> None:
        viz = PointCloudVisualizer(VisualizerConfig(max_range_m=2.0))
        viz.start_visualization()
        self.addCleanup(viz.close_visualizer)

        self.assertIsNotNone(viz._robot_artist)
        self.assertIsNotNone(viz._robot_arrow)
        self.assertIsNotNone(viz._hard_stop_patch)
        self.assertEqual(viz._robot_artist.get_zorder(), 2)
        self.assertEqual(viz._robot_arrow.get_zorder(), 3)
        self.assertEqual(viz._obstacle_artist.get_zorder(), 4)
        self.assertEqual(viz._boundary_artist.get_zorder(), 4)
        self.assertEqual(viz._goal_artist.get_zorder(), 5)
        self.assertLess(viz._hard_stop_patch.get_zorder(), viz._robot_artist.get_zorder())

        viz_no_box = PointCloudVisualizer(
            VisualizerConfig(max_range_m=1.0, show_hard_stop_box=False)
        )
        viz_no_box.start_visualization()
        self.addCleanup(viz_no_box.close_visualizer)
        self.assertIsNone(viz_no_box._hard_stop_patch)

        with self.assertRaises(ValueError):
            VisualizerConfig(hard_stop_min_x_m=0.35, hard_stop_range_m=0.31)


if __name__ == "__main__":
    unittest.main()
