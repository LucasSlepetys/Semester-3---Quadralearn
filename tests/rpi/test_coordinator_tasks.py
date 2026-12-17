from __future__ import annotations

import json
import math
import unittest

import numpy as np

from rpi.contracts import (
    GoalObservation,
    MotionCommand,
    NavState,
    OdomPose,
    PointCloud,
    PointTag,
    SystemState,
    TaskRequest,
)
from rpi.coordinator.tasks import (
    AutonomousSearchTask,
    ManualGoalConfig,
    ManualGoalTask,
    ManualTeleopConfig,
    ManualTeleopTask,
    SensorSnapshot,
    TaskOutcome,
)
from rpi.navigation import AutonomousNavigator, NavigationConfig
from rpi.navigation.goal_approach import GoalApproach
from rpi.navigation.obstacle_avoidance import PivotPlan, VfhAvoidance
from rpi.point_memory.point_cloud_memory import ObstacleMemory, ObstacleMemoryConfig


def _make_sensors(
    t_now: float,
    *,
    goal_obs: GoalObservation | None = None,
    camera_cloud: PointCloud | None = None,
    lidar_cloud: PointCloud | None = None,
    odom_pose: OdomPose | None = None,
) -> SensorSnapshot:
    return SensorSnapshot(
        t_now=t_now,
        camera_cloud=(
            camera_cloud if camera_cloud is not None else PointCloud.empty(t_now)
        ),
        goal_obs=(
            goal_obs if goal_obs is not None else GoalObservation.not_detected(t_now)
        ),
        lidar_cloud=lidar_cloud,
        odom_pose=odom_pose,
    )


class _FakeTeleopReceiver:
    """In-memory stand-in for RPiTeleopReceiver for deterministic unit tests."""

    def __init__(self) -> None:
        self.started: bool = False
        self.start_calls: int = 0
        self.close_calls: int = 0
        self._next_packet: frozenset[str] | None = None

    def push(self, keys: set[str] | frozenset[str] | list[str]) -> None:
        self._next_packet = frozenset(k.lower() for k in keys)

    def start(self) -> None:
        self.started = True
        self.start_calls += 1

    def receive_latest(self) -> frozenset[str] | None:
        pkt = self._next_packet
        self._next_packet = None
        return pkt

    def close(self) -> None:
        self.started = False
        self.close_calls += 1


class TestAutonomousSearchTask(unittest.TestCase):
    def test_enter_running_completed_and_exit(self) -> None:
        memory = ObstacleMemory(ObstacleMemoryConfig(odometry_shifting=False))
        navigator = AutonomousNavigator(
            NavigationConfig(
                avoidance_phase=1,
                odometry_shifting=False,
                scan_duration_s=0.0,
                entry_debounce_frames=3,
                arrival_threshold_m=0.05,
            )
        )
        task = AutonomousSearchTask(memory=memory, navigator=navigator)

        # Pre-populate memory to verify enter() resets it cleanly.
        memory.update(
            t_now=0.0,
            camera_points=PointCloud.from_xy(
                np.array([[0.4, 0.0]]), PointTag.BOUNDARY, 0.0
            ),
        )
        self.assertGreater(len(memory._snapshot), 0)

        req = TaskRequest.start(SystemState.AUTONOMOUS_SEARCH)
        task.enter(req, _make_sensors(1.0))
        self.assertEqual(len(memory._snapshot), 0)
        self.assertEqual(navigator.state, NavState.SEARCH)

        # Step 1: clear floor, searching forward.
        res_search = task.step(_make_sensors(1.1))
        self.assertEqual(res_search.outcome, TaskOutcome.RUNNING)
        self.assertEqual(res_search.nav_state, NavState.SEARCH)
        self.assertGreater(res_search.command.forward_m_s, 0.0)
        self.assertIsNotNone(res_search.point_cloud)

        # Feed 3 ArUco frames to pass entry debounce and trigger GOAL_REACHED.
        for idx, t_val in enumerate((1.2, 1.3, 1.4)):
            goal = GoalObservation(
                detected=True, x=0.03, y=0.0, marker_id=7, timestamp=t_val
            )
            res = task.step(_make_sensors(t_val, goal_obs=goal))
            if idx < 2:
                self.assertEqual(res.outcome, TaskOutcome.RUNNING)
            else:
                self.assertEqual(res.outcome, TaskOutcome.COMPLETED)
                self.assertEqual(res.nav_state, NavState.GOAL_REACHED)
                self.assertEqual(res.command.forward_m_s, 0.0)
                self.assertEqual(res.command.turn_rad_s, 0.0)
                self.assertEqual(res.command.source, "COORDINATOR")

        task.exit()
        self.assertEqual(navigator.state, NavState.INACTIVE)
        self.assertEqual(len(memory._snapshot), 0)

    def test_navigator_fault_stop_maps_to_task_fault(self) -> None:
        memory = ObstacleMemory(ObstacleMemoryConfig(odometry_shifting=False))
        navigator = AutonomousNavigator(
            NavigationConfig(
                avoidance_phase=1,
                odometry_shifting=False,
                scan_duration_s=0.0,
                sensor_timeout_s=0.5,
            )
        )
        task = AutonomousSearchTask(memory=memory, navigator=navigator)
        task.enter(TaskRequest.start(SystemState.AUTONOMOUS_SEARCH), _make_sensors(1.0))

        # Camera timestamp is 2.0 s stale (> 0.5 s timeout) -> NavState.FAULT_STOP.
        stale_goal = GoalObservation.not_detected(timestamp=0.0)
        res = task.step(_make_sensors(2.0, goal_obs=stale_goal))
        self.assertEqual(res.outcome, TaskOutcome.FAULT)
        self.assertEqual(res.nav_state, NavState.FAULT_STOP)
        self.assertEqual(res.command.forward_m_s, 0.0)
        self.assertEqual(res.command.turn_rad_s, 0.0)
        self.assertEqual(res.command.source, "COORDINATOR")
        self.assertIn("camera stale", res.message)
        self.assertIn("0.50s", res.message)


class TestManualGoalTask(unittest.TestCase):
    def test_zero_goal_completes_immediately(self) -> None:
        task = ManualGoalTask()
        req = TaskRequest.start(SystemState.MANUAL_GOAL, distance_m=0.0, angle_rad=0.0)
        task.enter(req, _make_sensors(5.0))
        res = task.step(_make_sensors(5.0))
        self.assertEqual(res.outcome, TaskOutcome.COMPLETED)
        self.assertEqual(res.command.forward_m_s, 0.0)
        self.assertEqual(res.command.turn_rad_s, 0.0)

    def test_esp32_aligned_velocity_defaults(self) -> None:
        nav_cfg = NavigationConfig()
        self.assertAlmostEqual(nav_cfg.max_forward_m_s, 0.015)
        self.assertAlmostEqual(nav_cfg.max_turn_rad_s, 0.060)

        goal_cfg = ManualGoalConfig()
        self.assertAlmostEqual(goal_cfg.default_speed_m_s, 0.015)
        self.assertAlmostEqual(goal_cfg.default_turn_rad_s, 0.060)
        self.assertAlmostEqual(goal_cfg.max_speed_m_s, 0.016)
        self.assertAlmostEqual(goal_cfg.max_turn_rad_s, 0.065)

        teleop_cfg = ManualTeleopConfig()
        self.assertAlmostEqual(teleop_cfg.max_forward_m_s, 0.015)
        self.assertAlmostEqual(teleop_cfg.max_turn_rad_s, 0.060)
        self.assertAlmostEqual(teleop_cfg.deadman_timeout_s, 0.40)

    def test_open_loop_forward_backward_turns_and_combined(self) -> None:
        task = ManualGoalTask()

        # Forward 0.015 m at default 0.015 m/s -> 1.0 s.
        req_fwd = TaskRequest.start(
            SystemState.MANUAL_GOAL, distance_m=0.015, use_odometry=False
        )
        task.enter(req_fwd, _make_sensors(10.0))
        res_mid = task.step(_make_sensors(10.5))
        self.assertEqual(res_mid.outcome, TaskOutcome.RUNNING)
        self.assertAlmostEqual(res_mid.command.forward_m_s, 0.015)
        self.assertAlmostEqual(res_mid.command.turn_rad_s, 0.0)
        self.assertEqual(res_mid.command.source, "MANUAL")

        res_done = task.step(_make_sensors(11.0))
        self.assertEqual(res_done.outcome, TaskOutcome.COMPLETED)
        self.assertEqual(res_done.command.forward_m_s, 0.0)

        # Backward -0.016 m with requested speed 0.50 m/s clamped to max 0.016 m/s -> 1.0 s.
        req_back = TaskRequest.start(
            SystemState.MANUAL_GOAL,
            distance_m=-0.016,
            speed_m_s=0.50,
            use_odometry=False,
        )
        task.enter(req_back, _make_sensors(20.0))
        res_b = task.step(_make_sensors(20.5))
        self.assertEqual(res_b.outcome, TaskOutcome.RUNNING)
        self.assertAlmostEqual(res_b.command.forward_m_s, -0.016)
        self.assertEqual(task.step(_make_sensors(21.0)).outcome, TaskOutcome.COMPLETED)

        # Combined: distance takes 1.0 s (0.015 m @ 0.015 m/s), CW turn takes 2.0 s (-0.12 rad @ 0.060 rad/s).
        req_comb = TaskRequest.start(
            SystemState.MANUAL_GOAL,
            distance_m=0.015,
            angle_rad=-0.12,
            use_odometry=False,
        )
        task.enter(req_comb, _make_sensors(30.0))
        res1 = task.step(_make_sensors(30.5))
        self.assertEqual(res1.outcome, TaskOutcome.RUNNING)
        self.assertAlmostEqual(res1.command.forward_m_s, 0.015)
        self.assertAlmostEqual(res1.command.turn_rad_s, -0.060)

        # After 1.2 s: distance axis is zeroed, turn continues.
        res2 = task.step(_make_sensors(31.2))
        self.assertEqual(res2.outcome, TaskOutcome.RUNNING)
        self.assertAlmostEqual(res2.command.forward_m_s, 0.0)
        self.assertAlmostEqual(res2.command.turn_rad_s, -0.060)

        # After 2.0 s: completed.
        res3 = task.step(_make_sensors(32.0))
        self.assertEqual(res3.outcome, TaskOutcome.COMPLETED)
        self.assertAlmostEqual(res3.command.turn_rad_s, 0.0)

    def test_closed_loop_odometry_distance_yaw_wrap_and_fault_on_none(self) -> None:
        task = ManualGoalTask()

        # Missing odometry -> FAULT.
        req_fault = TaskRequest.start(
            SystemState.MANUAL_GOAL, distance_m=0.20, use_odometry=True
        )
        task.enter(req_fault, _make_sensors(0.0, odom_pose=None))
        res_fault = task.step(_make_sensors(0.1, odom_pose=None))
        self.assertEqual(res_fault.outcome, TaskOutcome.FAULT)
        self.assertEqual(res_fault.command.forward_m_s, 0.0)

        # Closed-loop yaw wrap-around across +pi -> -pi (CCW turn of +0.60 rad starting at yaw=2.90).
        start_pose = OdomPose(0.0, 0.0, 0.0, 0.0, 0.0, 2.90, 1.0)
        req_turn = TaskRequest.start(
            SystemState.MANUAL_GOAL, angle_rad=0.60, use_odometry=True
        )
        task.enter(req_turn, _make_sensors(1.0, odom_pose=start_pose))

        # Step 1: yaw = 3.10 (+0.20 rad accumulated) -> still running.
        p1 = OdomPose(0.0, 0.0, 0.0, 0.0, 0.0, 3.10, 1.1)
        r1 = task.step(_make_sensors(1.1, odom_pose=p1))
        self.assertEqual(r1.outcome, TaskOutcome.RUNNING)
        self.assertGreater(r1.command.turn_rad_s, 0.0)

        # Step 2: wraps to -2.9831853 (~+0.20 rad more -> +0.40 total) -> still running.
        yaw2 = 3.10 + 0.20 - 2.0 * math.pi
        p2 = OdomPose(0.0, 0.0, 0.0, 0.0, 0.0, yaw2, 1.2)
        r2 = task.step(_make_sensors(1.2, odom_pose=p2))
        self.assertEqual(r2.outcome, TaskOutcome.RUNNING)

        # Step 3: +0.22 rad more (~+0.62 total >= 0.60 - 0.03) -> COMPLETED.
        yaw3 = yaw2 + 0.22
        p3 = OdomPose(0.0, 0.0, 0.0, 0.0, 0.0, yaw3, 1.3)
        r3 = task.step(_make_sensors(1.3, odom_pose=p3))
        self.assertEqual(r3.outcome, TaskOutcome.COMPLETED)
        self.assertEqual(r3.command.turn_rad_s, 0.0)

    def test_manual_goal_ignores_close_obstacles(self) -> None:
        task = ManualGoalTask()
        close_obstacle = PointCloud.from_xy(
            np.array([[0.05, 0.0], [0.06, 0.02]]), PointTag.OBSTACLE, 0.5
        )
        close_tape = PointCloud.from_xy(np.array([[0.05, 0.0]]), PointTag.BOUNDARY, 0.5)
        req = TaskRequest.start(
            SystemState.MANUAL_GOAL, distance_m=0.20, use_odometry=False
        )
        task.enter(
            req,
            _make_sensors(0.5, camera_cloud=close_tape, lidar_cloud=close_obstacle),
        )
        res = task.step(
            _make_sensors(1.0, camera_cloud=close_tape, lidar_cloud=close_obstacle)
        )
        self.assertEqual(res.outcome, TaskOutcome.RUNNING)
        self.assertGreater(res.command.forward_m_s, 0.0)


class TestManualTeleopTask(unittest.TestCase):
    def test_single_keys_combinations_and_contradictions(self) -> None:
        rx = _FakeTeleopReceiver()
        cfg = ManualTeleopConfig()
        task = ManualTeleopTask(receiver=rx, config=cfg)  # type: ignore[arg-type]

        task.enter(TaskRequest.start(SystemState.MANUAL_TELEOP), _make_sensors(1.0))
        self.assertTrue(rx.started)
        self.assertEqual(rx.start_calls, 1)

        cases = [
            (["w"], (cfg.max_forward_m_s, 0.0)),
            (["s"], (-cfg.max_forward_m_s, 0.0)),
            (["a"], (0.0, cfg.max_turn_rad_s)),
            (["d"], (0.0, -cfg.max_turn_rad_s)),
            (["w", "a"], (cfg.max_forward_m_s, cfg.max_turn_rad_s)),
            (["a", "d"], (0.0, 0.0)),
            (["w", "s"], (0.0, 0.0)),
            (["w", "a", "d"], (cfg.max_forward_m_s, 0.0)),
            (["q", "e", "i", "k", "j", "l", "r", "f", "c"], (0.0, 0.0)),
        ]
        t_now = 1.0
        for keys, (exp_fwd, exp_turn) in cases:
            t_now += 0.05
            rx.push(keys)
            res = task.step(_make_sensors(t_now))
            self.assertEqual(res.outcome, TaskOutcome.RUNNING)
            self.assertIs(type(res.command), MotionCommand)
            self.assertAlmostEqual(res.command.forward_m_s, exp_fwd)
            self.assertAlmostEqual(res.command.turn_rad_s, exp_turn)
            self.assertEqual(res.command.source, "MANUAL")

        task.exit()
        self.assertFalse(rx.started)
        self.assertEqual(rx.close_calls, 1)

    def test_deadman_timeout_key_release_and_exit_reset(self) -> None:
        rx = _FakeTeleopReceiver()
        cfg = ManualTeleopConfig(deadman_timeout_s=0.40)
        task = ManualTeleopTask(receiver=rx, config=cfg)  # type: ignore[arg-type]
        task.enter(TaskRequest.start(SystemState.MANUAL_TELEOP), _make_sensors(0.0))

        # Before any packet arrives at t=0.0, dead-man must keep velocities 0.0.
        r0 = task.step(_make_sensors(0.0))
        self.assertIs(type(r0.command), MotionCommand)
        self.assertEqual(r0.command.forward_m_s, 0.0)
        self.assertEqual(r0.command.turn_rad_s, 0.0)

        # Hold w + a -> forward + CCW turn.
        rx.push(["w", "a"])
        r1 = task.step(_make_sensors(0.2))
        self.assertIs(type(r1.command), MotionCommand)
        self.assertAlmostEqual(r1.command.forward_m_s, cfg.max_forward_m_s)
        self.assertAlmostEqual(r1.command.turn_rad_s, cfg.max_turn_rad_s)

        # Release all keys -> immediate zero velocity.
        rx.push([])
        r2 = task.step(_make_sensors(0.3))
        self.assertIs(type(r2.command), MotionCommand)
        self.assertEqual(r2.command.forward_m_s, 0.0)
        self.assertEqual(r2.command.turn_rad_s, 0.0)

        # Dead-man timeout (> 0.40 s without packet): velocity zeros cleanly.
        rx.push(["w"])
        r_active = task.step(_make_sensors(1.0))
        self.assertAlmostEqual(r_active.command.forward_m_s, cfg.max_forward_m_s)

        r_stale = task.step(_make_sensors(1.5))
        self.assertIs(type(r_stale.command), MotionCommand)
        self.assertEqual(r_stale.command.forward_m_s, 0.0)
        self.assertEqual(r_stale.command.turn_rad_s, 0.0)

        # Exit clears cached keys and closes receiver.
        task.exit()
        self.assertFalse(rx.started)
        self.assertEqual(rx.close_calls, 1)


class TestGoalApproachAndVfhAvoidance(unittest.TestCase):
    def test_blind_zone_entry_without_odom_times_out_cleanly(self) -> None:
        cfg = NavigationConfig(
            entry_debounce_frames=1,
            t_lost_timeout_s=1.0,
            cam_blind_trigger_m=0.27,
            arrival_threshold_m=0.05,
        )
        ga = GoalApproach(cfg)

        st0 = ga.update(
            GoalObservation(detected=True, x=0.20, y=0.0, marker_id=1, timestamp=1.0),
            odom_pose=None,
            t_now=1.0,
        )
        self.assertTrue(st0.goal_active)
        self.assertFalse(st0.goal_reached)

        st1 = ga.update(GoalObservation.not_detected(1.5), odom_pose=None, t_now=1.5)
        self.assertTrue(st1.goal_active)

        st2 = ga.update(GoalObservation.not_detected(2.1), odom_pose=None, t_now=2.1)
        self.assertFalse(st2.goal_active)
        self.assertFalse(st2.goal_reached)

    def test_blind_zone_odom_dropout_unlatches_and_times_out(self) -> None:
        cfg = NavigationConfig(
            entry_debounce_frames=1,
            t_lost_timeout_s=1.0,
            cam_blind_trigger_m=0.27,
            arrival_threshold_m=0.05,
        )
        ga = GoalApproach(cfg)
        p0 = OdomPose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)

        st0 = ga.update(
            GoalObservation(detected=True, x=0.20, y=0.0, marker_id=1, timestamp=1.0),
            odom_pose=p0,
            t_now=1.0,
        )
        self.assertTrue(st0.goal_active)

        # With valid odometry past t_lost_timeout_s, blind zone still holds.
        p1 = OdomPose(0.02, 0.0, 0.0, 0.0, 0.0, 0.0, 2.2)
        st1 = ga.update(GoalObservation.not_detected(2.2), odom_pose=p1, t_now=2.2)
        self.assertTrue(st1.goal_active)
        self.assertFalse(st1.goal_reached)

        # Dropping odometry to None unlatches the blind zone and times out cleanly.
        st2 = ga.update(GoalObservation.not_detected(2.3), odom_pose=None, t_now=2.3)
        self.assertFalse(st2.goal_active)
        self.assertFalse(st2.goal_reached)

    def test_blind_zone_with_valid_odom_reaches_goal_regression(self) -> None:
        cfg = NavigationConfig(
            entry_debounce_frames=1,
            t_lost_timeout_s=1.0,
            cam_blind_trigger_m=0.27,
            arrival_threshold_m=0.05,
        )
        ga = GoalApproach(cfg)
        p0 = OdomPose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)

        st0 = ga.update(
            GoalObservation(detected=True, x=0.20, y=0.0, marker_id=1, timestamp=1.0),
            odom_pose=p0,
            t_now=1.0,
        )
        self.assertTrue(st0.goal_active)
        self.assertFalse(st0.goal_reached)

        # Past t_lost_timeout_s while camera is blind, odometry propagates goal forward.
        p1 = OdomPose(0.10, 0.0, 0.0, 0.0, 0.0, 0.0, 2.2)
        st1 = ga.update(GoalObservation.not_detected(2.2), odom_pose=p1, t_now=2.2)
        self.assertTrue(st1.goal_active)
        self.assertFalse(st1.goal_reached)
        self.assertAlmostEqual(st1.distance_m, 0.10)

        # Entering arrival_threshold_m completes approach.
        p2 = OdomPose(0.17, 0.0, 0.0, 0.0, 0.0, 0.0, 3.0)
        st2 = ga.update(GoalObservation.not_detected(3.0), odom_pose=p2, t_now=3.0)
        self.assertTrue(st2.goal_active)
        self.assertTrue(st2.goal_reached)

    def test_vfh_plan_pivot_without_odom_uses_blind_pivot_step(self) -> None:
        cfg = NavigationConfig(
            avoidance_phase=2,
            odometry_shifting=True,
            vfh_blind_pivot_step_deg=45.0,
        )
        plan = VfhAvoidance(cfg).plan_pivot(
            PointCloud.empty(1.0),
            odom_pose=None,
            is_search_mode=False,
            latched_sign=None,
            billiard=None,
        )
        self.assertIsInstance(plan, PivotPlan)
        self.assertAlmostEqual(plan.target_angle_rad or 0.0, math.radians(45.0))
        self.assertEqual(plan.target_angle_rad, math.radians(45.0))
        self.assertIsNone(plan.target_world_yaw)


class TestPass2ConfigYawAndBlockedApproach(unittest.TestCase):
    def test_robot_config_defaults_match_esp32_cad_geometry(self) -> None:
        from rpi.config import (
            DEFAULT_BIND_IP,
            DEFAULT_CMD_PORT,
            DEFAULT_PC_IP,
            DEFAULT_TELEMETRY_PORT,
            DEFAULT_TELEOP_PORT,
            CameraConfig,
            RobotConfig,
        )

        cfg = RobotConfig()
        self.assertAlmostEqual(cfg.camera.cam_height_m, 0.1932)
        self.assertAlmostEqual(cfg.camera.cam_x_offset_m, 0.1687)
        self.assertAlmostEqual(cfg.camera.min_range_m, 0.18)
        self.assertAlmostEqual(cfg.memory.t_decay_s, 120.0)
        self.assertAlmostEqual(cfg.navigation.front_edge_offset_m, 0.21)
        self.assertAlmostEqual(cfg.navigation.min_front_x_m, 0.1515)
        self.assertAlmostEqual(cfg.navigation.sensor_timeout_s or 0.0, 1.0)
        self.assertAlmostEqual(cfg.navigation.robot_half_width_m, 0.135)
        self.assertAlmostEqual(cfg.navigation.hard_stop_m, 0.15)
        self.assertAlmostEqual(cfg.navigation.phase1_stop_dist_m, 0.20)
        self.assertAlmostEqual(cfg.navigation.phase1_resume_dist_m, 0.30)
        self.assertAlmostEqual(cfg.navigation.cam_blind_trigger_m, 0.40)
        self.assertAlmostEqual(cfg.navigation.arrival_threshold_m, 0.435)
        self.assertAlmostEqual(cfg.navigation.goal_blocked_arrival_m, 0.435)
        self.assertEqual(cfg.initial_mode, "idle")
        self.assertEqual(cfg.cmd_bind_ip, DEFAULT_BIND_IP)
        self.assertEqual(cfg.cmd_port, DEFAULT_CMD_PORT)
        self.assertEqual(cfg.teleop_receiver.port, DEFAULT_TELEOP_PORT)
        assert cfg.telemetry is not None
        self.assertEqual(cfg.telemetry.pc_ip, DEFAULT_PC_IP)
        self.assertEqual(cfg.telemetry.port, DEFAULT_TELEMETRY_PORT)

        with self.assertRaises(ValueError):
            CameraConfig(min_range_m=1.2, max_range_m=1.0)
        with self.assertRaises(ValueError):
            RobotConfig(initial_mode="invalid")
        with self.assertRaises(ValueError):
            NavigationConfig(min_front_x_m=-0.05)

    def test_straight_line_odom_yaw_compensation_phase1_and_phase2(self) -> None:
        for phase in (1, 2):
            with self.subTest(phase=phase):
                nav = AutonomousNavigator(
                    NavigationConfig(
                        avoidance_phase=phase,
                        scan_duration_s=0.0,
                        enable_yaw_compensation=True,
                        use_billiard_sweep=(phase == 2),
                    )
                )
                nav.start()
                p0 = OdomPose(0.0, 0.0, 0.15, 0.0, 0.0, 0.0, 1.0)
                cmd0 = nav.step(PointCloud.empty(1.0), p0, None, {"cam": 1.0}, 1.0)
                self.assertGreater(cmd0.forward_m_s, 0.0)
                self.assertAlmostEqual(cmd0.turn_rad_s, 0.0)

                # CCW drift (+0.08 rad) -> corrective CW turn (< 0).
                p_drift = OdomPose(0.02, 0.0, 0.15, 0.0, 0.0, 0.08, 1.1)
                cmd_corr = nav.step(
                    PointCloud.empty(1.1), p_drift, None, {"cam": 1.1}, 1.1
                )
                self.assertGreater(cmd_corr.forward_m_s, 0.0)
                self.assertLess(cmd_corr.turn_rad_s, 0.0)

                # Missing odom -> zero turn.
                cmd_no_odom = nav.step(
                    PointCloud.empty(1.2), None, None, {"cam": 1.2}, 1.2
                )
                self.assertAlmostEqual(cmd_no_odom.turn_rad_s, 0.0)

                # Disabled yaw compensation -> zero turn even with drifted odom & billiard on.
                nav.stop()
                nav.reconfigure(enable_yaw_compensation=False)
                nav.start()
                nav.step(PointCloud.empty(2.0), p0, None, {"cam": 2.0}, 2.0)
                cmd_off = nav.step(
                    PointCloud.empty(2.1), p_drift, None, {"cam": 2.1}, 2.1
                )
                self.assertGreater(cmd_off.forward_m_s, 0.0)
                self.assertAlmostEqual(cmd_off.turn_rad_s, 0.0)

    def test_blocked_approach_stops_cleanly_without_pivoting(self) -> None:
        # Obstacle at x=0.25 m is inside r_hard = 0.21 + 0.10 = 0.31 m.
        wall = PointCloud.from_xy(np.array([[0.25, 0.0]]), PointTag.OBSTACLE, 1.0)
        for phase in (1, 2):
            with self.subTest(phase=phase, case="within_blocked_arrival"):
                nav = AutonomousNavigator(
                    NavigationConfig(
                        avoidance_phase=phase,
                        scan_duration_s=0.0,
                        entry_debounce_frames=1,
                    )
                )
                nav.start()
                goal = GoalObservation(True, x=0.22, y=0.0, marker_id=1, timestamp=1.0)
                cmd = nav.step(wall, None, goal, {"cam": 1.0}, 1.0)
                self.assertEqual(nav.state, NavState.GOAL_REACHED)
                self.assertEqual(cmd.forward_m_s, 0.0)
                self.assertEqual(cmd.turn_rad_s, 0.0)
                self.assertEqual(nav.get_debug_state()["motion_phase"], "DRIVING")

            with self.subTest(phase=phase, case="beyond_blocked_arrival_holds"):
                nav = AutonomousNavigator(
                    NavigationConfig(
                        avoidance_phase=phase,
                        scan_duration_s=0.0,
                        entry_debounce_frames=1,
                    )
                )
                nav.start()
                goal = GoalObservation(True, x=0.50, y=0.0, marker_id=1, timestamp=1.0)
                cmd = nav.step(wall, None, goal, {"cam": 1.0}, 1.0)
                self.assertEqual(nav.state, NavState.APPROACH)
                self.assertEqual(cmd.forward_m_s, 0.0)
                self.assertEqual(cmd.turn_rad_s, 0.0)
                self.assertEqual(nav.get_debug_state()["motion_phase"], "DRIVING")

    def test_under_chassis_point_does_not_deadlock_approach_and_real_block_recovers(
        self,
    ) -> None:
        from rpi.config import CHASSIS_HALF_LENGTH_M

        under_chassis = PointCloud.from_xy(
            np.array([[0.10, 0.02], [0.05, -0.08]]), PointTag.BOUNDARY, 1.0
        )
        frontal_block = PointCloud.from_xy(
            np.array([[0.25, 0.0]]), PointTag.OBSTACLE, 1.1
        )
        for phase in (1, 2):
            with self.subTest(phase=phase):
                nav = AutonomousNavigator(
                    NavigationConfig(
                        avoidance_phase=phase,
                        scan_duration_s=0.0,
                        entry_debounce_frames=1,
                        min_front_x_m=CHASSIS_HALF_LENGTH_M,
                    )
                )
                # INACTIVE debug state serializes cleanly.
                json.dumps(nav.get_debug_state(), allow_nan=False)

                nav.start()
                goal1 = GoalObservation(True, x=0.50, y=0.0, marker_id=1, timestamp=1.0)
                cmd1 = nav.step(under_chassis, None, goal1, {"camera": 1.0}, 1.0)
                self.assertEqual(nav.state, NavState.APPROACH)
                self.assertGreater(cmd1.forward_m_s, 0.0)
                dbg1 = nav.get_debug_state()
                self.assertFalse(dbg1["blocked_in_approach"])
                self.assertIsNone(dbg1["min_front_dist_m"])
                self.assertAlmostEqual(dbg1["goal_dist_m"], 0.50, places=3)
                self.assertAlmostEqual(dbg1["goal_yaw_deg"], 0.0, places=1)
                json.dumps(dbg1, allow_nan=False)

                # Genuine obstacle at x=0.25 inside [0.1515, 0.31] triggers hard stop.
                goal2 = GoalObservation(True, x=0.50, y=0.0, marker_id=1, timestamp=1.1)
                cmd2 = nav.step(frontal_block, None, goal2, {"camera": 1.1}, 1.1)
                self.assertEqual(nav.state, NavState.APPROACH)
                self.assertEqual(cmd2.forward_m_s, 0.0)
                self.assertEqual(cmd2.turn_rad_s, 0.0)
                dbg2 = nav.get_debug_state()
                self.assertTrue(dbg2["blocked_in_approach"])
                self.assertAlmostEqual(dbg2["min_front_dist_m"], 0.25, places=3)
                self.assertAlmostEqual(dbg2["r_hard_m"], 0.31, places=3)
                json.dumps(dbg2, allow_nan=False)

                # Clearing obstacle resumes forward motion.
                goal3 = GoalObservation(True, x=0.50, y=0.0, marker_id=1, timestamp=1.2)
                cmd3 = nav.step(PointCloud.empty(1.2), None, goal3, {"camera": 1.2}, 1.2)
                self.assertEqual(nav.state, NavState.APPROACH)
                self.assertGreater(cmd3.forward_m_s, 0.0)
                dbg3 = nav.get_debug_state()
                self.assertFalse(dbg3["blocked_in_approach"])
                self.assertIsNone(dbg3["min_front_dist_m"])
                self.assertGreater(dbg3["last_cmd_fwd_m_s"], 0.0)
                json.dumps(dbg3, allow_nan=False)

    def test_navigator_debug_state_json_safe_and_fault_reason_details(self) -> None:
        nav = AutonomousNavigator(
            NavigationConfig(
                avoidance_phase=1,
                scan_duration_s=0.0,
                entry_debounce_frames=1,
                sensor_timeout_s=0.50,
            )
        )
        nav.start()

        # SEARCH with empty cloud (min_front_dist_m == None, not inf).
        nav.step(PointCloud.empty(1.0), None, None, {"camera": 1.0}, 1.0)
        dbg_search = nav.get_debug_state()
        self.assertEqual(dbg_search["state"], "SEARCH")
        self.assertIsNone(dbg_search["min_front_dist_m"])
        self.assertFalse(dbg_search["goal_active"])
        self.assertIsNone(dbg_search["fault_reason"])
        json.dumps(dbg_search, allow_nan=False)

        # Stale camera -> FAULT_STOP with descriptive fault_reason.
        nav.step(PointCloud.empty(2.0), None, None, {"camera": 1.2}, 2.0)
        self.assertEqual(nav.state, NavState.FAULT_STOP)
        dbg_fault = nav.get_debug_state()
        self.assertEqual(dbg_fault["state"], "FAULT_STOP")
        self.assertIsNotNone(dbg_fault["fault_reason"])
        self.assertIn("camera stale", dbg_fault["fault_reason"])
        self.assertIn("0.80s > 0.50s", dbg_fault["fault_reason"])
        json.dumps(dbg_fault, allow_nan=False)

        # Reset clears diagnostics and fault_reason.
        nav.reset()
        dbg_reset = nav.get_debug_state()
        self.assertIsNone(dbg_reset["fault_reason"])
        self.assertFalse(dbg_reset["blocked_in_approach"])
        self.assertIsNone(dbg_reset["min_front_dist_m"])
        json.dumps(dbg_reset, allow_nan=False)

        # Missing timestamps -> descriptive reason.
        nav.start()
        nav.step(PointCloud.empty(3.0), None, None, None, 3.0)
        self.assertEqual(nav.state, NavState.FAULT_STOP)
        self.assertEqual(
            nav.get_debug_state()["fault_reason"], "missing sensor timestamps"
        )

    def test_timed_walk_yaw_stabilization_and_pure_turn_prefers_odom_yaw(self) -> None:
        task = ManualGoalTask()
        p0 = OdomPose(0.0, 0.0, 0.15, 0.0, 0.0, 0.0, 10.0)
        req_timed = TaskRequest.start(SystemState.MANUAL_GOAL, duration_s=2.0)
        task.enter(req_timed, _make_sensors(10.0, odom_pose=p0))

        # Drifted +0.10 rad CCW -> corrective CW turn (< 0) while walking forward.
        p_drift = OdomPose(0.01, 0.0, 0.15, 0.0, 0.0, 0.10, 10.5)
        r_mid = task.step(_make_sensors(10.5, odom_pose=p_drift))
        self.assertEqual(r_mid.outcome, TaskOutcome.RUNNING)
        self.assertGreater(r_mid.command.forward_m_s, 0.0)
        self.assertLess(r_mid.command.turn_rad_s, 0.0)

        # Missing odom falls back to 0.0 turn without faulting.
        r_no_odom = task.step(_make_sensors(11.0, odom_pose=None))
        self.assertEqual(r_no_odom.outcome, TaskOutcome.RUNNING)
        self.assertAlmostEqual(r_no_odom.command.turn_rad_s, 0.0)

        r_done = task.step(_make_sensors(12.0, odom_pose=p_drift))
        self.assertEqual(r_done.outcome, TaskOutcome.COMPLETED)

        # Pure turn with use_odometry=False and use_odom_yaw=None prefers closed-loop odom yaw.
        req_turn = TaskRequest.start(
            SystemState.MANUAL_GOAL, angle_rad=0.50, use_odometry=False
        )
        task.enter(req_turn, _make_sensors(20.0, odom_pose=p0))
        r_t1 = task.step(
            _make_sensors(20.2, odom_pose=OdomPose(0.0, 0.0, 0.15, 0.0, 0.0, 0.25, 20.2))
        )
        self.assertEqual(r_t1.outcome, TaskOutcome.RUNNING)
        # Completes at t=20.4s (< 8.3s open-loop duration) once odom reaches 0.50 rad.
        r_t2 = task.step(
            _make_sensors(20.4, odom_pose=OdomPose(0.0, 0.0, 0.15, 0.0, 0.0, 0.50, 20.4))
        )
        self.assertEqual(r_t2.outcome, TaskOutcome.COMPLETED)

        # Explicitly requiring odom yaw when odom is missing -> FAULT.
        req_req = TaskRequest.start(
            SystemState.MANUAL_GOAL, angle_rad=0.50, use_odom_yaw=True
        )
        task.enter(req_req, _make_sensors(30.0, odom_pose=None))
        self.assertEqual(
            task.step(_make_sensors(30.1, odom_pose=None)).outcome, TaskOutcome.FAULT
        )

    def test_manual_goal_distance_scaling_open_loop_and_odom(self) -> None:
        cfg = ManualGoalConfig(
            open_loop_distance_scale=1.25, odom_distance_scale=1.50
        )
        task = ManualGoalTask(config=cfg)

        # Open-loop: 0.015 m * 1.25 / 0.015 m/s = 1.25 s.
        req_ol = TaskRequest.start(
            SystemState.MANUAL_GOAL, distance_m=0.015, use_odometry=False
        )
        task.enter(req_ol, _make_sensors(0.0))
        self.assertEqual(task.step(_make_sensors(1.10)).outcome, TaskOutcome.RUNNING)
        self.assertEqual(task.step(_make_sensors(1.25)).outcome, TaskOutcome.COMPLETED)

        # Closed-loop: 0.10 m raw odom * 1.50 = 0.15 m target.
        p0 = OdomPose(0.0, 0.0, 0.15, 0.0, 0.0, 0.0, 10.0)
        req_cl = TaskRequest.start(
            SystemState.MANUAL_GOAL, distance_m=0.15, use_odometry=True
        )
        task.enter(req_cl, _make_sensors(10.0, odom_pose=p0))
        self.assertEqual(
            task.step(
                _make_sensors(10.5, odom_pose=OdomPose(0.08, 0.0, 0.15, 0.0, 0.0, 0.0, 10.5))
            ).outcome,
            TaskOutcome.RUNNING,
        )
        self.assertEqual(
            task.step(
                _make_sensors(11.0, odom_pose=OdomPose(0.10, 0.0, 0.15, 0.0, 0.0, 0.0, 11.0))
            ).outcome,
            TaskOutcome.COMPLETED,
        )


if __name__ == "__main__":
    unittest.main()
