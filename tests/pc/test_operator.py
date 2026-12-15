from __future__ import annotations

import json
import math
import sys
import threading
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

from pc import main as pc_main
from pc import operator as pc_operator
from pc import teleop_sender as pc_teleop_sender
from pc.operator import OperatorClient, format_status, parse_command


class TestPCOperatorAndMain(unittest.TestCase):
    def test_pc_import_isolation(self) -> None:
        self.assertIsNotNone(pc_main)
        self.assertIsNotNone(pc_operator)
        self.assertIsNotNone(pc_teleop_sender)
        self.assertNotIn("rpi", sys.modules)

    def test_parse_command(self) -> None:
        self.assertIsNone(parse_command("   "))
        for line, expected in (
            ("status", ("get_status", {})),
            ("prepare", ("prepare", {})),
            ("floor", ("confirm_on_floor", {})),
            ("start", ("start", {})),
            ("pause", ("pause", {})),
            ("stop", ("pause", {})),
            ("home", ("home_stop", {})),
            ("disable_pwm", ("disable_pwm", {})),
            ("odom_reset", ("odom_reset", {})),
            ("auto phase2 yaw=off", ("start_autonomous", {"avoidance_mode": "phase2", "yaw_comp": False})),
            ("demo r1 stand=5", ("run_routine", {"name": "r1", "stand_s": 5.0})),
            ("luna start", ("luna_start_sweep", {})),
            ("luna stop", ("luna_stop_sweep", {})),
        ):
            self.assertEqual(parse_command(line), expected)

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


if __name__ == "__main__":
    unittest.main()
