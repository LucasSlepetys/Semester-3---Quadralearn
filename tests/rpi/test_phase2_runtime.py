"""PC commands, UDP telemetry and virtual serial link for Phase 2. No hardware."""
import threading
import math
import unittest
from unittest.mock import patch

from pc.operator import OperatorClient, OperatorMonitor, format_status, parse_command
from pc.telemetry_receiver import PCWifiReceiver
from rpi.contracts import PointCloud, PointTag
from rpi.navigation.phase2_map import RouteMap

if __package__:
    from . import test_phase1_runtime as rig
else:
    import test_phase1_runtime as rig


class Phase2Integration(unittest.TestCase):
    # Reuse the existing board, real Pi coordinator, loopback HTTP/UDP fixture,
    # and rate-limited serial transport without modifying the Phase 1 tests.
    setUp = rig.Phase1Integration.setUp
    wait = rig.Phase1Integration.wait
    command = rig.Phase1Integration.command

    def test_serial_framing_heartbeats_and_arrival(self):
        # This fixture name selects a 115200 baud UART with fragmented reads.
        b = self.board
        self.assertFalse(self.pc.send(*parse_command("auto phase2"))["ok"])
        self.assertEqual(self.command("start phase2")["status"]["config"]["avoidance_mode"], "phase2")
        self.wait(lambda: b.v > .11, 8)
        self.assertTrue(b.sweeping)
        self.assertFalse(self.pc.send(*parse_command("gait crawl"))["ok"])
        # A visible goal takes over while the robot is already walking.
        self.scene.goal = (.62, .14)
        self.wait(lambda: b.w > 0 and b.v > 0, 2)
        self.wait(lambda: self.last_packet.nav_state.value == "APPROACH", 2)
        self.assertEqual(self.last_packet.arena["shape"], [10, 10])
        self.assertEqual(self.last_packet.nav_state.value, "APPROACH")
        self.assertEqual(self.last_packet.goal.marker_id, 7)
        self.assertLessEqual(b.v/.12 + b.w/.6, 1.00001)
        status = self.pc.get_status()
        self.assertIn("Luna sampled sweep", format_status(status))
        self.assertTrue(status["nav_debug"]["phase2"])
        self.scene.goal = (.269, 0)
        self.wait(lambda: not b.sweeping and b.v == b.w == 0, 6)
        self.assertTrue(any("Goal reached" in e["message"] for e in self.pc.get_status()["events"]))
        self.command("stop")
        self.assertFalse(b.armed)
        self.command("gait crawl")
        self.command("start phase1")
        self.assertEqual(self.pc.get_status()["config"]["avoidance_mode"], "phase1")
        self.command("stop")
        self.assertGreater(len(self.uart.beats), 10)
        self.assertLess(max(b-a for a,b in zip(self.uart.beats, self.uart.beats[1:])), 1.5)

    def test_dropout_http_map_and_stopped_selection(self):
        self.command("start")
        self.command("auto phase2 yaw=off")
        self.wait(lambda: self.board.v > 0, 7)
        self.assertFalse(self.pc.send("start_phase1")["ok"])
        self.scene.tape = True
        self.wait(lambda: self.last_packet is not None and len(self.last_packet.point_cloud) > 0)
        monitor = OperatorMonitor(self.pc, threading.Event(), True)
        monitor.last_udp = 0
        monitor.poll()
        packet = PCWifiReceiver._decode_packet(monitor.take_map())
        self.assertTrue(len(packet.point_cloud))
        self.assertEqual(len(packet.arena["cells"]), 100)
        self.assertIsNotNone(packet.arena["target"])
        self.assertIn(packet.phase, ("DRIVING", "SETTLING", "SCANNING", "PIVOTING"))
        self.board.lost = True
        self.wait(lambda: self.board.v == self.board.w == 0, 1.4)
        self.wait(lambda: self.pc.get_status()["state"] == "FAULT_STOP", 4)
        self.assertTrue(any(e["error"] and "NO_SIGNAL" in e["message"]
                            for e in self.pc.get_status()["events"]))
        self.command("stop")
        self.command("gait trot 50")
        self.assertEqual(self.pc.get_status()["config"]["max_forward_m_s"], .06)

    def test_phase2_operator_heartbeat_and_stop(self):
        self.pc = OperatorClient("127.0.0.1", self.servers[0].bound_port, monitored=True)
        self.command("start phase2")
        self.wait(lambda: self.pc.get_status()["state"] == "FAULT_STOP", 5)
        self.assertIn("PC operator link lost", self.pc.get_status()["message"])
        self.assertFalse(any(v or w for _,v,w in self.board.commands))
        self.command("stop")
        self.assertFalse(self.board.armed)

    def test_search_curve_at_75_percent_does_not_require_a_new_scan(self):
        b = self.board
        self.command("gait trot 75")
        self.command("start phase2")
        self.wait(lambda: b.v == .09, 7)
        self.wait(lambda: b.w != 0, 6)
        self.wait(lambda: b.v > 0 and b.w != 0, 6)
        self.assertGreaterEqual(b.v, .06-1.e-6)
        self.assertLessEqual(b.v/.12 + abs(b.w)/.6, 1.00001)
        self.assertTrue(b.sweeping)
        self.command("stop")
        self.assertFalse(b.armed)
        self.assertEqual((b.v, b.w), (0., 0.))

    def test_search_curve_respects_stride_and_stop(self):
        b = self.board
        self.command("gait trot 50")
        self.command("start phase2")
        self.wait(lambda: b.v == .06, 7)
        frame = self.scene.get_latest
        def approaching_tape():
            obs, _ = frame()
            return obs, PointCloud.from_xy([(.65, -.10)], PointTag.BOUNDARY, obs.timestamp)
        self.scene.get_latest = approaching_tape
        self.wait(lambda: b.w != 0. and b.v > 0, 10)
        self.assertAlmostEqual(b.v, .06)
        self.assertLessEqual(abs(b.w), .30)
        self.assertTrue(b.sweeping)
        self.command("stop")
        self.assertEqual((b.v, b.w), (0., 0.))

    def test_planner_error_visible_and_stop_remains_usable(self):
        self.board.hit = True  # Route choice only runs on an actual obstruction.
        with patch.object(RouteMap, "route", side_effect=ValueError("test map error")):
            self.command("start phase2")
            self.wait(lambda: self.pc.get_status()["state"] == "FAULT_STOP", 7)
            self.assertTrue(any(e["error"] and "test map error" in e["message"]
                                for e in self.pc.get_status()["events"]))
        self.assertFalse(self.board.v or self.board.w)
        self.command("stop")
        self.assertFalse(self.board.armed)

    def test_selected_half_trot_reaches_marker_without_halving_speed_again(self):
        self.command("gait trot 50")
        self.scene.goal = (.482, 0)
        self.command("start phase2")
        self.wait(lambda: self.board.v > 0., 7)
        self.assertAlmostEqual(self.board.v, .060)
        self.scene.goal = (.269, 0)
        self.wait(lambda: self.board.v == 0. and not self.board.sweeping, 4)
        self.assertTrue(any("Goal reached" in e["message"] for e in self.pc.get_status()["events"]))
        self.command("stop")

    def test_floor_goal_leaves_camera_while_coordinator_is_driving(self):
        from rpi.config import CAMERA_X_OFFSET_M
        b = self.board
        get_frame = self.scene.get_latest
        def floor_camera():
            ahead = .41 - b.x
            # The paper is 3.8 cm off centre. It should need no final pivot.
            self.scene.goal = (ahead, -.038) if ahead > CAMERA_X_OFFSET_M + .155 else None
            return get_frame()

        self.scene.get_latest = floor_camera
        self.command("gait trot 75")
        self.command("start phase2")
        self.wait(lambda: b.v > 0., 7)
        self.wait(lambda: self.scene.goal is None and b.v > 0., 5)
        self.wait(lambda: b.v == b.w == 0. and not b.sweeping, 6)
        status = self.pc.get_status()
        self.assertTrue(any("Goal reached" in e["message"] for e in status["events"]), status["message"])
        self.assertTrue(any("odometry" in e["message"] and "Paper" in e["message"]
                            for e in status["events"]))
        self.assertLessEqual(math.hypot(.41-b.x-CAMERA_X_OFFSET_M, .038), .15)
        self.assertTrue(all(v == 0 or abs(v-.09) < 1.e-7 for _,v,_ in b.commands))
        self.assertTrue(all(w == 0 for _,_,w in b.commands))
        self.command("stop")

    def test_continuous_finish_across_old_pivot_threshold_and_diagnostics(self):
        # The controller must keep issuing both axes through the handoff.
        # This is deliberately a constant lateral reading from the camera.
        b = self.board
        read = self.scene.get_latest
        def camera():
            x = .58 - b.x
            self.scene.goal = (x, .081) if x >= .33 else None
            return read()
        self.scene.get_latest = camera
        self.command("gait trot 75")
        self.command("start phase2")
        self.wait(lambda: b.v > 0 and b.w > 0, 7)
        self.wait(lambda: self.scene.goal is None, 6)
        self.wait(lambda: b.v == b.w == 0. and not b.sweeping, 6)
        info = self.pc.get_status()
        events = [e["message"] for e in info["events"]]
        self.assertTrue(any("Goal reached" in line for line in events), events)
        self.assertTrue(any("Approaching paper using camera" in line for line in events), events)
        self.assertTrue(any("odometry" in line for line in events), events)
        self.assertFalse(any("PIVOTING" in line for line in events))
        walking = [i for i, (_,v,w) in enumerate(b.commands) if v > 0]
        self.assertTrue(walking)
        for _, v, w in b.commands[walking[0]:walking[-1]+1]:
            self.assertGreaterEqual(v, .06-1.e-8)
            self.assertLessEqual(v, .09+1.e-8)
        self.command("stop")

    def test_steering_survives_marker_loss_reacquisition_and_operator_stop(self):
        b = self.board
        self.command("gait trot 75")
        self.scene.goal = (1.3, .18)
        self.command("start phase2")
        self.wait(lambda: b.v > 0 and b.w > 0, 7)
        self.assertAlmostEqual(b.v,.09)
        mark = len(b.commands)
        self.scene.goal = None
        self.wait(lambda: self.pc.get_status()["nav_debug"]["goal_age_s"] > .8, 3)
        self.assertGreater(b.v,0)
        self.scene.goal = (1.13, -.28)
        self.wait(lambda: b.w < 0 and b.v > 0, 3)
        self.assertLess(b.v,.09)
        self.assertGreaterEqual(b.v,.06)
        for _, v, w in b.commands[mark:]:
            self.assertGreaterEqual(v,.06-1.e-8)
            self.assertLessEqual(v/.12 + abs(w)/.6,1.+1.e-8)
        self.assertEqual(self.last_packet.nav_state.value, "APPROACH")
        self.command("stop")
        self.assertEqual((b.v,b.w),(0.,0.))
        self.assertFalse(b.armed)

    def test_selected_turn_rate_survives_operator_and_uart(self):
        self.command("gait trot 75")
        self.scene.goal = (.26, -.42)  # Sharp change of heading needs a pivot.
        self.command("start phase2")
        self.wait(lambda: self.board.w != 0., 7)
        self.assertAlmostEqual(self.board.w, -.45)
        self.assertEqual(self.board.v, 0.)
        self.command("stop")
        self.assertEqual((self.board.v,self.board.w), (0.,0.))

    def weak_approach(self):
        # Feed real coordinator/serial code a 4 mm/s body drift at the expo pose.
        # The ESP step counter can advance without the body actually moving.
        b = self.board
        advance, status = b._advance, b.latest_status
        def slow():
            saved = b.v
            b.v = .004 if saved else 0.
            advance()
            b.v = saved
        def feedback():
            current, age = status()
            current.update(applied_motion={"forward_m_s": b.v, "yaw_rate_rad_s": b.w},
                           requested_motion={"yaw_rate_rad_s": b.w}, crawl={"step_count": 42})
            return current, age
        b._advance, b.latest_status = slow, feedback
        self.scene.goal = (.471, -.035)
        self.command("start phase2")
        self.wait(lambda: b.v > 0., 7)
        self.assertAlmostEqual(b.v,.120)
        self.wait(lambda: b.v == b.w == 0., 4)
        snap = self.pc.get_status()
        self.assertEqual(snap["state"], "AUTONOMOUS_SEARCH")
        self.assertTrue(any("RECOVERING" in e["message"] and "travel" in e["message"]
                            for e in snap["events"]))
        self.assertTrue(any("step count 42" in e["message"] for e in snap["events"]))
        self.assertTrue(any("yaw applied" in e["message"] for e in snap["events"]))
        return b

    def test_operator_can_stop_during_progress_rescan(self):
        b = self.weak_approach()
        self.command("stop")
        self.assertFalse(b.armed)
        self.assertFalse(b.v or b.w)
        self.assertEqual(self.pc.get_status()["state"], "IDLE")

    def test_repeated_weak_motion_stays_active_and_operator_can_stop(self):
        b = self.weak_approach()
        self.wait(lambda: b.w != 0, 3)
        self.wait(lambda: b.v > 0., 6)
        self.wait(lambda: b.w != 0, 6)
        snap = self.pc.get_status()
        self.assertEqual(snap["state"], "AUTONOMOUS_SEARCH")
        self.assertTrue(b.sweeping)
        self.command("stop")
        self.assertFalse(b.armed)
        self.assertFalse(b.v or b.w)
