"""Deterministic Phase 1 tests using the installed robot geometry and no hardware."""
from __future__ import annotations

import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np

from rpi.config import CameraConfig, default_memory_config, default_navigation_config
from rpi.contracts import GoalObservation, MotionCommand, NavState, OdomPose, PointCloud, PointTag
from rpi.coordinator.runtime_monitor import SearchChecks
from rpi.esp32_comm.esp32_interface import Esp32Interface
from rpi.navigation import AutonomousNavigator
from rpi.point_memory import ObstacleMemory


def pose(now, yaw=0.0, x=0.0):
    return OdomPose(x, 0, .15, 0, 0, yaw, now)


class NavigationTests(unittest.TestCase):
    def setUp(self):
        self.nav = AutonomousNavigator(default_navigation_config())
        self.nav.set_speed_limits(.12, .60)
        self.nav.start()
        self.assertStopped(self.tick(0))

    def tick(self, now, hits=(), yaw=0, marker=None, tag=PointTag.BOUNDARY):
        goal = GoalObservation(True, *marker, 7, now) if marker else GoalObservation.not_detected(now)
        cloud = PointCloud.from_xy(hits, tag, now)
        return self.nav.step(cloud, pose(now, yaw), goal, {"cam": now}, now)

    def assertStopped(self, cmd):
        self.assertEqual((cmd.forward_m_s, cmd.turn_rad_s), (0, 0))

    def test_tape_stop_same_direction_across_wrap_then_clear(self):
        self.assertStopped(self.tick(3.1))
        self.assertEqual(self.tick(3.3).forward_m_s, .12)
        slowed = self.tick(3.4, [[.5, 0]])
        self.assertGreater(slowed.forward_m_s, .03)
        self.assertLess(slowed.forward_m_s, .12)
        tape = [[.38, 0], [.35, -.23]]
        self.assertStopped(self.tick(3.5, tape, 3.1))
        self.assertStopped(self.tick(4.0, tape, 3.1))
        self.assertEqual(self.tick(4.2, tape, 3.1).turn_rad_s, .6)
        self.assertEqual(self.tick(4.8, tape, -2.8).turn_rad_s, .6)
        self.assertStopped(self.tick(5.9, yaw=-2.1))
        # Right looks clearer now but the original escape has not finished.
        blocked = [[.37, 0], [.29, .22]]
        self.assertStopped(self.tick(9.2, blocked, -2.1))
        self.assertEqual(self.tick(9.9, blocked, -2.1).turn_rad_s, .6)
        self.assertStopped(self.tick(11.6, yaw=-1.05))
        self.assertStopped(self.tick(14.7, yaw=-1.05))
        self.assertEqual(self.tick(14.9, yaw=-1.05).forward_m_s, .12)

    def test_choose_right_when_left_is_blocked_then_abort_if_too_close(self):
        wall = [[.38, 0], [.31, .23]]
        self.assertStopped(self.tick(3.3, wall, tag=PointTag.OBSTACLE))
        self.assertEqual(self.tick(4, wall).turn_rad_s, -.6)
        self.assertStopped(self.tick(4.1, [[.12, .20]]))
        self.assertEqual(self.nav.state, NavState.FAULT_STOP)
        self.assertIn("turning footprint", self.nav.get_debug_state()["fault_reason"])

    def test_pivot_without_yaw_progress_times_out(self):
        self.assertStopped(self.tick(3.3, [[.34, 0]]))
        self.assertEqual(self.tick(4.0).turn_rad_s, .6)
        self.assertStopped(self.tick(10.5))
        self.assertEqual(self.nav.state, NavState.FAULT_STOP)

    def test_goal_in_front_of_lidar_and_tape_behind(self):
        self.assertStopped(self.tick(.1, marker=(.6, 0)))
        self.assertStopped(self.tick(.3, marker=(.6, 0)))
        self.assertGreater(self.tick(3.3, [[.56, 0]], marker=(.56, 0)).forward_m_s, 0)
        # Reaching the cube itself must be possible even if Luna sees its face.
        self.assertGreater(self.tick(4, [[.438, 0]], marker=(.438, 0),
                                     tag=PointTag.OBSTACLE).forward_m_s, 0)
        self.assertStopped(self.tick(4.2, [[.43, 0], [.57, 0]], marker=(.43, 0)))
        self.assertEqual(self.nav.state, NavState.GOAL_REACHED)
        self.assertStopped(self.tick(8))

    def test_initial_close_marker_waits_for_scan_and_nearby_tape(self):
        self.assertStopped(self.tick(.1, marker=(.43, 0)))
        self.assertStopped(self.tick(.3, marker=(.43, 0)))
        self.assertEqual(self.nav.state, NavState.APPROACH)
        self.assertStopped(self.tick(3.3, [[.41, 0]], marker=(.43, 0)))
        self.assertEqual(self.nav.state, NavState.GOAL_BLOCKED)

    def test_tape_before_marker_stops_and_reports_blocked(self):
        self.tick(.1, marker=(.8, 0))
        self.tick(.2, marker=(.8, 0))
        self.assertStopped(self.tick(3.3, [[.38, 0]], marker=(.71, 0)))
        self.assertStopped(self.tick(4.0, [[.38, 0]], marker=(.71, 0)))
        self.assertEqual(self.nav.state, NavState.GOAL_BLOCKED)

    def test_one_frame_cannot_lock_and_blind_approach_is_limited(self):
        self.tick(3.3, marker=(.74, 0))
        self.tick(3.3, marker=(.74, 0))
        self.assertEqual(self.nav.state, NavState.SEARCH)
        self.assertStopped(self.tick(3.5, marker=(.74, 0)))
        self.assertGreater(self.tick(4.2, marker=(.69, 0)).forward_m_s, 0)
        self.assertStopped(self.tick(4.8))
        self.assertStopped(self.tick(7.4))
        self.assertEqual(self.nav.state, NavState.SEARCH)
        self.assertEqual(self.nav.get_debug_state()["motion_phase"], "SCANNING")

    def test_transformed_map_and_expiry(self):
        mem = ObstacleMemory(default_memory_config())
        mem.update(1, pose(1), PointCloud.from_xy([[.64, 0]], PointTag.OBSTACLE, 1),
                   PointCloud.from_xy([[.84, 0]], PointTag.BOUNDARY, 1),
                   goal=GoalObservation(True, .91, 0., 7, 1))
        cloud = mem.update(2, pose(2, math.pi / 2, .14), None, PointCloud.empty(2))
        np.testing.assert_allclose(cloud.xy, [[0, -.5], [0, -.7]], atol=1e-6)
        self.assertAlmostEqual(mem.remembered_goal.y, -.77)
        # Check both sides of the configured memory duration.
        expiry = 1. + mem.config.t_decay_s
        self.assertEqual(len(mem.update(expiry, pose(expiry), None, PointCloud.empty(expiry))), 2)
        after = expiry + .1
        self.assertEqual(len(mem.update(after, pose(after), None, PointCloud.empty(after))), 0)
        self.assertIsNone(mem.remembered_goal)


class SensorTests(unittest.TestCase):
    def test_dead_imu_frozen_pan_and_frozen_odometry(self):
        checks = SearchChecks()
        board = SimpleNamespace(get_imu=lambda: None, luna_pan=(0, 0, True))
        def evaluate(now, age=0.1):
            return checks.check(now, board, {"start_active": True}, age, None, pose(now),
                                PointCloud.empty(now), True, True, MotionCommand(.12),
                                max_camera_age=.65)
        self.assertIn("IMU", evaluate(0)[0])
        self.assertIn("camera", evaluate(.7, .66)[0])
        board.get_imu = lambda: True
        board.luna_pan = (3.3, 0, True)
        self.assertIn("both sides", evaluate(3.3)[0])
        checks.begin(4)
        board.luna_pan = (4, -.4, True)
        self.assertEqual(evaluate(4), ("", ""))
        board.luna_pan = (6.6, .4, True)
        self.assertIn("no odometry progress", evaluate(6.6)[1])

    def test_zero_queued_during_nonzero_reply_and_loop_stall(self):
        now = [5.0]
        client = Mock()
        esp = Esp32Interface(client, clock=lambda: now[0])
        esp._healthy = True
        commands = []
        def request(module, cmd, params):
            commands.append(params["forward_m_s"])
            if len(commands) == 2:
                esp.send_motion_command(MotionCommand())
            return {"accepted": True}
        client.request.side_effect = request
        for speed in [0, .12]:
            esp.send_motion_command(MotionCommand(speed))
            esp._flush_pending_motion()
        esp._flush_pending_motion()
        self.assertEqual(commands, [0, .12, 0])
        esp.send_motion_command(MotionCommand(.12))
        esp._flush_pending_motion()
        now[0] += .9
        esp._flush_pending_motion()
        self.assertEqual(commands[-2:], [.12, 0])
        self.assertEqual(esp.last_motion_error, "COORDINATOR_TIMEOUT")

    def test_camera_red_stripe_and_aruco_in_same_frame(self):
        try:
            from cv2 import aruco
        except ImportError:
            self.skipTest("OpenCV with ArUco is required for this frame test")
        from rpi.sensors.camera_interface import CameraInterface, _body_rotation
        cfg = CameraConfig()
        cam = CameraInterface(config=cfg)
        rotation = _body_rotation(cfg.cam_pitch_rad, cfg.cam_roll_rad)
        frame = np.full((480, 640, 3), 255, dtype=np.uint8)
        frame[110:130, 30:610] = [10, 12, 225]  # Inside the calibrated Lab range.
        dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
        draw = aruco.generateImageMarker if hasattr(aruco, "generateImageMarker") else aruco.drawMarker
        frame[300:355, 295:350] = draw(dictionary, 7, 55)[:, :, None]
        tape = cam._detect_boundary(frame, rotation, 1)
        goal = cam._detect_aruco(frame, rotation, 1)
        self.assertEqual(cam.red_pixels, 20 * 580)
        self.assertGreater(len(tape), 10)
        self.assertTrue(np.all(tape.tags == PointTag.BOUNDARY))
        self.assertEqual(goal.marker_id, 7)
        self.assertTrue(.45 < goal.x < .70)
        self.assertLess(abs(goal.y), .04)

    def test_tape_uses_only_calibrated_lab_pixels(self):
        try:
            from cv2 import aruco
        except ImportError:
            self.skipTest("OpenCV with ArUco is required for this frame test")
        from rpi.sensors.camera_interface import CameraInterface, _body_rotation
        cfg = CameraConfig()
        cam = CameraInterface(config=cfg)
        rotation = _body_rotation(cfg.cam_pitch_rad, cfg.cam_roll_rad)
        frame = np.full((480, 640, 3), 255, dtype=np.uint8)
        # Both patches fall inside the former HSV expansion, outside calibrated Lab.
        frame[80:220, 30:260] = [10, 12, 125]
        frame[90:240, 370:580] = [140, 120, 196]
        self.assertEqual(len(cam._detect_boundary(frame, rotation, 1)), 0)
        self.assertEqual(cam.red_pixels, 0)
        frame[110:130, 280:360] = [10, 12, 225]
        hits = cam._detect_boundary(frame, rotation, 2)
        self.assertEqual(cam.red_pixels, 20 * 80)
        self.assertGreater(len(hits), 0)
        self.assertTrue(np.all(np.abs(hits.xy[:, 1]) < .06))
