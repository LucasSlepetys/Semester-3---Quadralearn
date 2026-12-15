"""On localhost only. A fake UART client is the sole simulated robot boundary."""
from __future__ import annotations

import dataclasses
import json
import socket
import threading
import time
import unittest
import urllib.request
from unittest.mock import patch

from rpi import main
from rpi.config import RobotConfig
from rpi.contracts import GoalObservation, PointCloud
from rpi.esp32_comm.esp32_interface import Esp32Interface, Esp32InterfaceConfig
from rpi.pc_comm.teleop_receiver import RPiTeleopReceiver, trot_teleop_limits


class Link:
    info = {"trot_settings": {"initial_percent": 25, "forward_m_s": 0.12, "yaw_rad_s": 0.60}}

    def __init__(self):
        self.gait = "crawl"
        self.armed = False
        self.calls = []
        self.speed = (0, 0)

    def connect(self):
        pass

    def close(self):
        pass

    def request(self, module, command, params):
        assert module == "locomotion"
        self.calls.append((command, params))
        if command == "select_gait":
            if self.armed:
                return {"accepted": False, "code": "LOCO_NOT_ALLOWED"}
            self.gait = params["gait"]
            self.speed = (0, 0)
        elif command == "start":
            self.armed = True
        elif command == "stop":
            self.armed = False
            self.speed = (0, 0)
            return {"accepted": True, "code": "LOCO_ALREADY_STOPPED"}
        elif command == "set_motion":
            self.speed = (params["forward_m_s"], params["yaw_rate_rad_s"])
        else:
            raise AssertionError(command)
        return {"id": len(self.calls), "accepted": True, "code": "LOCO_OK"}

    def latest_status(self):
        return {"state": "STATE_STANDING", "gait": self.gait, "start_active": self.armed,
                "pwm_state": "PWM_DISABLED"}, 0.0


class TestGaitPath(unittest.TestCase):
    def test_limits(self):
        settings = Link.info["trot_settings"]
        self.assertEqual(trot_teleop_limits(settings, None), (0.03, 0.15, 25))
        self.assertEqual(trot_teleop_limits(settings, 100), (0.12, 0.60, 100))
        for bad in (False, 0, 1.5, 101):
            with self.assertRaises(ValueError):
                trot_teleop_limits(settings, bad)
        with self.assertRaises(ValueError):
            trot_teleop_limits({}, 50)

    def test_http_udp_serial_path(self):
        stop, ready = threading.Event(), threading.Event()
        link = Link()
        interface = Esp32Interface(link, Esp32InterfaceConfig(enable_imu=False, enable_odometry=False))
        servers, errors = [], []
        server_class = main.CommandServer
        cfg = RobotConfig()
        receiver = RPiTeleopReceiver(dataclasses.replace(cfg.teleop_receiver, bind_ip="127.0.0.1", port=0))

        class Camera:
            def __init__(self, **kw):
                pass

            def start(self):
                pass

            def stop(self):
                pass

            def get_latest(self):
                ready.set()
                if stop.is_set():
                    raise KeyboardInterrupt
                now = time.monotonic()
                return GoalObservation(detected=False, timestamp=now), PointCloud.empty(now)

        def server(*args):
            servers.append(server_class(*args))
            return servers[-1]

        def run():
            try:
                main.run(esp32_port="mock", initial_mode="idle", hz=30, cmd_port=0,
                         cmd_bind_ip="127.0.0.1", enable_telemetry=False, enable_luna=False,
                         enable_odometry=False, enable_teleop=True, enable_cmd_server=True, dry_run=False)
            except Exception as exc:
                errors.append(exc)
                ready.set()

        def send(cmd, **params):
            url = f"http://127.0.0.1:{servers[0].bound_port}/cmd"
            req = urllib.request.Request(url, data=json.dumps({"cmd": cmd, "params": params}).encode(),
                                         headers={"Content-Type": "application/json"})
            with urllib.request.urlopen(req, timeout=4) as response:
                return json.load(response)

        def wait_speed(expected):
            end = time.monotonic() + 1.6
            while link.speed != expected and time.monotonic() < end:
                time.sleep(0.01)
            self.assertEqual(link.speed, expected)

        with (patch.object(main, "CameraInterface", Camera),
              patch.object(main, "CommandServer", side_effect=server),
              patch.object(main, "RPiTeleopReceiver", return_value=receiver),
              patch.object(main.Esp32Interface, "from_port", return_value=interface),
              socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender):
            thread = threading.Thread(target=run, daemon=True)
            thread.start()
            try:
                self.assertTrue(ready.wait(3))
                self.assertFalse(errors)
                self.assertFalse(send("select_gait", gait="trot", percent=101)["ok"])
                self.assertTrue(send("select_gait", gait="trot", percent=100)["ok"])
                self.assertIn(("select_gait", {"gait": "trot"}), link.calls)
                self.assertFalse(link.armed)
                self.assertTrue(send("start")["ok"])
                self.assertTrue(send("start_teleop")["ok"])
                self.assertEqual(send("select_gait", gait="crawl")["code"], "TASK_ACTIVE")
                for keys, expected in ((["a"], (0.0, 0.60)), (["d"], (0.0, -0.60)),
                                       (["w", "a"], (0.12, 0.60))):
                    payload = json.dumps({"keys": keys, "gait": "crawl"}).encode()
                    sender.sendto(payload, ("127.0.0.1", receiver.bound_port))
                    wait_speed(expected)
                wait_speed((0.0, 0.0))  # UDP deadman
                self.assertTrue(send("pause")["ok"])
                self.assertTrue(link.armed)
                self.assertEqual(send("select_gait", gait="crawl")["code"], "LOCO_NOT_ALLOWED")
                self.assertEqual(link.gait, "trot")
                self.assertTrue(send("home_stop")["ok"])
                self.assertIn(("stop", {}), link.calls)
                self.assertTrue(send("select_gait", gait="crawl")["ok"])
                self.assertTrue(send("start")["ok"])
                self.assertTrue(send("start_teleop")["ok"])
                sender.sendto(b'{"keys":["s","d"]}', ("127.0.0.1", receiver.bound_port))
                wait_speed((-0.015, -0.060))
                self.assertTrue(send("stop")["ok"])
                self.assertFalse(link.armed)
            finally:
                stop.set()
                thread.join(4)
                self.assertFalse(thread.is_alive())
                self.assertFalse(errors)
