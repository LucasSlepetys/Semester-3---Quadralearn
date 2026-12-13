from __future__ import annotations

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


if __name__ == "__main__":
    unittest.main()
