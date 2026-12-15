"""PC -> real HTTP server -> coordinator -> UART requests, plus UDP and HTTP maps.

No Pi pins or motors. The simulated serial endpoint deliberately stalls for a
large status transfer every second and returns asynchronously sampled odometry.
"""
from __future__ import annotations

import dataclasses
import json
from types import SimpleNamespace
import math
import threading
import time
import unittest
from unittest.mock import patch

from pc.operator import OperatorClient, OperatorMonitor, parse_command
from pc.telemetry_receiver import PCWifiReceiver, ReceiverConfig
from rpi import main
from rpi.config import RobotConfig
from rpi.contracts import GoalObservation, PointCloud, PointTag
from rpi.esp32_comm.esp32_interface import Esp32Interface
from rpi.esp32_comm.robot_client import RobotClient


class VirtualBoard:
    info = {"trot_settings": {"initial_percent": 25, "forward_m_s": 0.12, "yaw_rad_s": 0.60}}

    def __init__(self):
        self.armed = self.sweeping = False
        self.gait = "crawl"
        self.v = self.w = self.x = self.y = self.yaw = 0.0
        self.at = time.monotonic()
        self.start_time = self.at
        self.last_delay = self.at
        self.commands = []
        self.hit = False
        self.lost = False
        self.reject_sweep = False

    def _advance(self):
        now = time.monotonic()
        dt = now - self.at
        self.at = now
        self.yaw += self.w * dt
        self.x += self.v * dt * math.cos(self.yaw)
        self.y += self.v * dt * math.sin(self.yaw)

    def connect(self): pass
    def close(self): pass

    def latest_status(self):
        return {"gait": self.gait, "start_active": self.armed, "prepared": True,
                "floor_confirmed": True, "state": "STATE_WALKING" if self.v or self.w else "STATE_STANDING",
                "pwm_state": "PWM_DISABLED", "problem": []}, 0.05

    def delay(self):
        if time.monotonic() - self.last_delay >= 1:
            self.last_delay = time.monotonic()
            time.sleep(0.27)
        time.sleep(0.028)
        self._advance()

    def get_imu(self):
        self.delay()
        return dict(accepted=True, data={k: {"quality": "VALID", "age_us": 2000, "value_rad": angle}
                   for k, angle in (("yaw", self.yaw), ("roll", 0), ("pitch", 0))})

    def request(self, module, command, params):
        self.delay()
        result = {"accepted": True, "code": "COMM_OK", "id": 8}
        sample = dict(quality="VALID", status="OK", age_us=1200, sampled_at_us=int(self.at*1e6))
        if module == "locomotion":
            if command == "select_gait":
                if self.armed:
                    return dict(accepted=False, code="LOCO_NOT_ALLOWED")
                self.gait = params["gait"]
            elif command == "set_motion":
                self.v, self.w = params["forward_m_s"], params["yaw_rate_rad_s"]
                self.commands.append((time.monotonic(), self.v, self.w))
            elif command == "start":
                self.armed = True
            elif command == "stop":
                self.armed = False
                self.v = self.w = 0.0
                result["code"] = "LOCO_ALREADY_STOPPED"
            else:
                raise AssertionError(command)
        elif module == "odometry" and command == "get_snapshot":
            result["data"] = dict(sample, reset_epoch=1, pose=dict(
                x_m=self.x, y_m=self.y, z_m=0.15, roll_rad=0, pitch_rad=0, yaw_rad=self.yaw))
        elif module == "luna":
            if command == "get_snapshot":
                hits = [[.38, 0.0], [.35, -.22]] if self.hit else []
                result["data"] = dict(sample, sweeping=self.sweeping, points_xy_m=hits,
                                      servo_angle_rad=.7*math.sin(2*math.pi*(self.at-self.start_time)/3))
                if self.lost:
                    result["data"].update(quality="UNAVAILABLE", status="NO_SIGNAL")
            elif command == "start_sweep":
                if self.reject_sweep:
                    return dict(accepted=False, code="LUNA_HW_ERROR")
                self.sweeping = True
            elif command == "stop_sweep":
                self.sweeping = False
            else:
                raise AssertionError(command)
        else:
            raise AssertionError(module)
        return result


class TimedUART:
    """A virtual 8N1 return wire with periodic 3.2 kB status and small reads."""

    def __init__(self, board):
        self.board = board
        self.board.delay = board._advance
        self.beats = []
        self.pending = bytearray()
        self.outgoing = bytearray()
        self.next_status = self.last_read = time.monotonic()
        self.budget = 0

    def open(self):
        self.next_status = time.monotonic() + 1

    def reset_input_buffer(self):
        self.pending.clear()

    def close(self):
        pass

    def status(self):
        return dict(self.board.latest_status()[0], boot_id=1, padding="x"*2930)

    def enqueue(self, payload):
        if not self.pending:
            self.last_read = time.monotonic()
            self.budget = 0
        self.pending.extend((json.dumps(payload, separators=(",", ":")) + "\n").encode())

    @property
    def in_waiting(self):
        now = time.monotonic()
        if now >= self.next_status:
            self.enqueue(dict(version=1, type="status", module="locomotion", status=self.status()))
            self.next_status += 1
        self.budget += (now - self.last_read) * (115200 / 10)
        self.last_read = now
        # Do not impose a second throughput cap on slow Windows scheduler ticks.
        return min(len(self.pending), int(self.budget))

    def read(self, size):
        self.budget -= size
        data = bytes(self.pending[:size])
        del self.pending[:size]
        return data

    def write(self, data):
        data = data[:64]
        self.outgoing.extend(data)
        if b"\n" not in self.outgoing:
            return len(data)
        req = json.loads(self.outgoing)
        self.outgoing.clear()
        cmd, module = req["command"], req["module"]
        reply = dict(version=1, type="reply", accepted=True, code="COMM_OK", module=module)
        if cmd == "get_info":
            reply["info"] = dict(self.board.info, heartbeat_interval_us=250000, heartbeat_timeout_us=1500000)
        elif cmd == "heartbeat":
            self.beats.append(time.monotonic())
        elif cmd == "get_status":
            reply["status"] = self.status()
        elif module == "imu":
            reply.update(self.board.get_imu())
        else:
            reply.update(self.board.request(module, cmd, req["params"]))
        reply["id"] = req["id"]
        self.enqueue(reply)
        return len(data)


class Scene:
    def __init__(self):
        self.shutdown = threading.Event()
        self.goal = None
        self.tape = False

    def start(self): pass
    def stop(self): pass

    def get_latest(self):
        if self.shutdown.is_set():
            raise KeyboardInterrupt
        now = time.monotonic()
        goal = (GoalObservation(True, *self.goal, 7, now) if self.goal
                else GoalObservation.not_detected(now))
        tape = [[.66, .22], [.66, .21]] if self.tape else []
        return goal, PointCloud.from_xy(tape, PointTag.BOUNDARY, now)


class Phase1Integration(unittest.TestCase):
    def setUp(self):
        self.board = board = VirtualBoard()
        self.scene = scene = Scene()
        self.rx = PCWifiReceiver(ReceiverConfig(bind_ip="127.0.0.1", port=0, timeout_s=.08))
        self.rx.start()
        self.last_packet = None
        self.addCleanup(self.rx.close)
        cfg = RobotConfig()
        client = board
        if self._testMethodName == "test_serial_framing_heartbeats_and_arrival":
            self.uart = TimedUART(board)
            fake_serial = SimpleNamespace(Serial=lambda **kwargs: self.uart)
            stub = patch.dict("sys.modules", {"serial": fake_serial})
            stub.start()
            self.addCleanup(stub.stop)
            client = RobotClient("virtual-gpio")
        self.esp = esp = Esp32Interface(client, dataclasses.replace(cfg.esp32, enable_luna=True))
        self.servers = []
        self.errors = []
        server_class = main.CommandServer

        def server(*args):
            srv = server_class(*args)
            self.servers.append(srv)
            return srv

        def run():
            try:
                with (patch.object(main, "CameraInterface", return_value=scene),
                      patch.object(main, "CommandServer", side_effect=server),
                      patch.object(main.Esp32Interface, "from_port", return_value=esp)):
                    main.run(esp32_port="mock", enable_luna=True, cmd_bind_ip="127.0.0.1",
                             cmd_port=0, pc_ip="127.0.0.1", telemetry_port=self.rx._sock.getsockname()[1],
                             enable_teleop=False, hz=cfg.loop_hz)
            except Exception as exc:
                self.errors.append(exc)

        thread = threading.Thread(target=run, daemon=True)
        thread.start()
        def finish():
            scene.shutdown.set()
            thread.join(5)
            self.assertFalse(thread.is_alive())
            self.assertFalse(self.errors)
        self.addCleanup(finish)
        self.wait(lambda: self.servers and self.servers[0].bound_port)
        self.pc = OperatorClient("127.0.0.1", self.servers[0].bound_port)

    def wait(self, predicate, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.errors:
                raise self.errors[0]
            # Drain the UDP socket like the actual PC map. An unread socket
            # otherwise fills up before the robot has finished its initial scan.
            packet = self.rx.receive()
            if packet is not None:
                self.last_packet = packet
            if predicate():
                return
            time.sleep(.045)
        self.fail(f"Timeout. Last commands {self.board.commands[-6:]} "
                  f"Status {self.pc.get_status() if hasattr(self, 'pc') else self.errors}")

    def command(self, name):
        reply = self.pc.send(*parse_command(name))
        self.assertTrue(reply.get("ok"), reply)
        return reply

    def test_search_pan_turn_rescan_goal_and_stop(self):
        b = self.board
        self.assertEqual(b.gait, "trot")
        self.assertFalse(b.armed)
        self.assertFalse(self.pc.send("start_autonomous").get("ok"))
        self.assertEqual(self.pc.get_status()["config"]["max_forward_m_s"], .12)
        self.scene.tape = True
        t0 = time.monotonic()
        self.command("start phase1")
        self.wait(lambda: b.sweeping)
        self.assertFalse(self.pc.send("select_gait", {"gait":"crawl"})["ok"])
        self.wait(lambda: b.v > .11, 6)
        self.assertGreaterEqual(time.monotonic()-t0, 3.1)
        self.assertFalse(any(v or w for _, v, w in b.commands[:-1]))
        self.scene.tape = False
        b.hit = True
        self.wait(lambda: b.v == 0)
        self.wait(lambda: b.w > 0)
        b.hit = False
        self.wait(lambda: b.w == 0, 4)
        self.assertGreater(b.yaw, .84)
        self.wait(lambda: b.v > 0, 6)
        self.scene.goal = (.66, .23)
        self.wait(lambda: b.w > .2 and b.v == 0)
        self.scene.goal = (.61, 0)
        self.wait(lambda: b.v > .05)
        packet = self.last_packet
        self.assertTrue(packet.goal.detected)
        self.assertEqual(packet.goal.marker_id, 7)
        self.scene.goal = None
        self.wait(lambda: not self.last_packet.goal.detected and self.last_packet.remembered_goal is not None)
        self.scene.goal = (.58, 0)
        b.hit = True
        self.wait(lambda: b.v == b.w == 0.0)
        self.wait(lambda: not b.sweeping)
        status = self.pc.get_status()
        self.assertEqual(status["state"], "IDLE")
        self.assertTrue(any("Goal blocked" in e["message"] for e in status["events"]))
        self.command("stop")
        self.command("gait crawl")
        self.assertEqual(self.pc.get_status()["config"]["max_forward_m_s"], .015)
        self.command("gait trot 50")
        self.assertEqual(self.pc.get_status()["config"]["max_forward_m_s"], .06)
        self.command("gait trot")
        self.assertEqual(self.pc.get_status()["config"]["max_forward_m_s"], .12)

    def test_udp_http_memory_and_luna_dropout(self):
        self.scene.tape = True
        self.scene.goal = (.73, .1)
        time.sleep(.24)
        self.scene.tape = False
        self.scene.goal = None
        time.sleep(.17)
        monitor = OperatorMonitor(self.pc, threading.Event(), True)
        monitor.last_udp = 0
        monitor.poll()
        packet = PCWifiReceiver._decode_packet(monitor.take_map())
        self.assertTrue(len(packet.point_cloud))
        self.assertEqual(packet.remembered_goal.marker_id, 7)
        self.command("start")
        self.command("auto phase1")
        self.wait(lambda: self.board.v > 0, 6)
        self.board.lost = True
        self.wait(lambda: self.board.v == 0, 1)
        self.wait(lambda: self.pc.get_status()["state"] == "FAULT_STOP", 4)
        self.assertTrue(any("NO_SIGNAL" in str(e) for e in self.pc.get_status()["events"]))
        self.command("stop")

    def test_short_luna_gap_forces_a_complete_new_scan(self):
        self.command("start phase1")
        self.wait(lambda: self.board.v > 0, 6)
        self.board.lost = True
        self.wait(lambda: self.board.v == 0, 1)
        self.board.lost = False
        recovered = time.monotonic()
        self.wait(lambda: self.board.v > 0, 6)
        self.assertGreaterEqual(time.monotonic() - recovered, 3.1)
        self.command("stop")
        self.assertFalse(self.board.armed)
        self.assertEqual(self.board.v, 0)

    def test_serial_framing_heartbeats_and_arrival(self):
        self.assertEqual(self.board.gait, "trot")
        self.command("start phase1")
        self.wait(lambda: self.board.v == .12, 7)
        self.scene.goal = (.58, 0)
        self.wait(lambda: self.board.v == 0)
        # A stale sample requires a full stationary sweep before resuming.
        self.wait(lambda: 0 < self.board.v < .12, 6)
        self.scene.goal = (.43, 0)
        self.wait(lambda: self.board.v == 0 and not self.board.sweeping)
        self.assertTrue(any("Goal reached" in e["message"] for e in self.pc.get_status()["events"]))
        self.command("stop")
        beats = self.uart.beats
        self.assertGreater(len(beats), 10)
        self.assertLess(max(b - a for a, b in zip(beats, beats[1:])), 1.5)

    def test_pc_disconnect_requires_stop(self):
        monitor = OperatorMonitor(OperatorClient("127.0.0.1", self.servers[0].bound_port,
                                                  monitored=True), threading.Event(), False)
        self.pc = monitor.client
        self.command("start phase1")
        next_poll = 0.0

        def watch_until_driving():
            nonlocal next_poll
            if time.monotonic() >= next_poll:
                monitor.poll()
                next_poll = time.monotonic() + 0.45
            return self.board.v > 0

        self.wait(watch_until_driving, 6)
        # An unrelated console viewing status cannot keep the original session alive.
        other = OperatorClient("127.0.0.1", self.servers[0].bound_port, monitored=True)
        self.wait(lambda: other.send("get_status")["status"]["state"] == "FAULT_STOP", 4)
        self.wait(lambda: self.board.v == self.board.w == 0)
        self.assertIn("PC operator link lost", self.pc.get_status()["message"])
        monitor.poll()
        self.assertFalse(self.pc.send("start_phase1")["ok"])
        self.command("stop")

    def test_rejected_sweep_stops_before_walking(self):
        self.board.reject_sweep = True
        self.command("start phase1")
        self.wait(lambda: self.pc.get_status()["state"] == "FAULT_STOP")
        self.assertFalse(any(v or w for _, v, w in self.board.commands))
        self.assertTrue(any("LUNA_HW_ERROR" in str(e) for e in self.pc.get_status()["events"]))
