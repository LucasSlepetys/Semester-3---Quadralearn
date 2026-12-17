from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from enum import Enum
from typing import Any

try:
    from ..contracts import (
        GoalObservation,
        MotionCommand,
        NavState,
        OdomPose,
        PointCloud,
    )
except ImportError:
    from rpi.contracts import (  # pyright: ignore[reportMissingImports]
        GoalObservation,
        MotionCommand,
        NavState,
        OdomPose,
        PointCloud,
    )

try:
    from .goal_approach import GoalApproach, GoalStatus
    from .obstacle_avoidance import (
        BilliardSweepPolicy,
        PivotPlan,
        VfhAvoidance,
        WalkStopTurnAvoidance,
    )
except ImportError:
    from rpi.navigation.goal_approach import (  # pyright: ignore[reportMissingImports]
        GoalApproach,
        GoalStatus,
    )
    from rpi.navigation.obstacle_avoidance import (  # pyright: ignore[reportMissingImports]
        BilliardSweepPolicy,
        PivotPlan,
        VfhAvoidance,
        WalkStopTurnAvoidance,
    )

__all__ = ["AutonomousNavigator", "NavState", "NavigationConfig"]


class _MotionPhase(Enum):
    DRIVING = "DRIVING"
    PIVOTING = "PIVOTING"
    SETTLING = "SETTLING"
    SCANNING = "SCANNING"


@dataclass
class NavigationConfig:
    # General
    max_forward_m_s: float = 0.015
    max_turn_rad_s: float = 0.060
    robot_half_width_m: float = 0.135
    front_edge_offset_m: float = 0.21
    min_front_x_m: float = 0.0
    sensor_timeout_s: float | None = 0.50
    # Goal Approach
    entry_debounce_frames: int | None = 3
    t_lost_timeout_s: float = 3.5
    cam_blind_trigger_m: float = 0.35
    arrival_threshold_m: float = 0.20
    goal_blocked_arrival_m: float = 0.25
    # Shared Avoidance & Straight-Line Yaw Hold
    avoidance_phase: int = 1
    scan_duration_s: float | None = 2.0
    hard_stop_m: float = 0.10
    safety_margin_m: float = 0.04
    odometry_shifting: bool = True
    enable_yaw_compensation: bool = True
    yaw_kp: float = 0.5
    max_yaw_correction_rad_s: float = 0.045
    # Phase 1
    braking_horizon_s: float = 2.3
    min_walk_m_s: float = 0.032
    settle_s: float = 0.65
    blocked_confirm_s: float = 0.6
    target_hold_s: float = 0.55
    phase1_stop_dist_m: float = 0.20
    phase1_resume_dist_m: float = 0.30
    phase1_min_turn_deg: float = 45.0
    phase1_max_turn_deg: float = 135.0
    phase1_kp_turn: float = 1.0
    phase1_gradual_slowdown: bool = True
    phase1_goal_align_tol_deg: float = 10.0
    # Phase 2 (VFH+ & Billiard)
    use_billiard_sweep: bool = True
    vfh_blind_pivot_step_deg: float = 45.0
    range_gate_m: float = 0.40
    num_sectors: int = 36
    min_valley_deg: float = 10.0
    dead_end_fov_deg: float = 75.0
    max_walk_steer_deg: float = 75.0
    w_target: float = 1.0
    w_prev: float = 0.2
    kp_turn: float = 1.0
    billiard_bounce_deg: float = 130.0
    tabu_half_angle_deg: float = 30.0
    tabu_history_size: int = 2

    def __post_init__(self) -> None:
        for key in ("braking_horizon_s", "min_walk_m_s", "settle_s", "blocked_confirm_s", "target_hold_s"):
            value = getattr(self, key)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{key} must be finite and positive")
        raw_phase: Any = self.avoidance_phase
        if (
            isinstance(raw_phase, bool)
            or not isinstance(raw_phase, int)
            or raw_phase not in (1, 2)
        ):
            raise ValueError(f"Unsupported avoidance_phase: {raw_phase!r}")

        raw_sectors: Any = self.num_sectors
        if (
            isinstance(raw_sectors, bool)
            or not isinstance(raw_sectors, int)
            or raw_sectors <= 0
        ):
            raise ValueError(f"num_sectors must be > 0, got {raw_sectors!r}")

        raw_timeout: Any = self.sensor_timeout_s
        if raw_timeout is not None and (
            isinstance(raw_timeout, bool)
            or not isinstance(raw_timeout, (int, float))
            or not math.isfinite(raw_timeout)
            or raw_timeout < 0.0
        ):
            raise ValueError(
                "sensor_timeout_s must be finite >= 0 or None, " f"got {raw_timeout!r}"
            )

        raw_debounce: Any = self.entry_debounce_frames
        if raw_debounce is not None and (
            isinstance(raw_debounce, bool) or not isinstance(raw_debounce, int)
        ):
            raise ValueError(
                f"entry_debounce_frames must be an int or None, got {raw_debounce!r}"
            )

        raw_scan: Any = self.scan_duration_s
        if raw_scan is not None and (
            isinstance(raw_scan, bool)
            or not isinstance(raw_scan, (int, float))
            or not math.isfinite(raw_scan)
        ):
            raise ValueError(
                f"scan_duration_s must be finite or None, got {raw_scan!r}"
            )

        raw_shifting: Any = self.odometry_shifting
        if not isinstance(raw_shifting, bool):
            raise TypeError(f"odometry_shifting must be a bool, got {raw_shifting!r}")

        if not isinstance(self.enable_yaw_compensation, bool):
            raise TypeError(
                "enable_yaw_compensation must be a bool, "
                f"got {self.enable_yaw_compensation!r}"
            )
        for name in (
            "min_front_x_m",
            "yaw_kp",
            "max_yaw_correction_rad_s",
            "goal_blocked_arrival_m",
        ):
            raw_val: Any = getattr(self, name)
            if (
                isinstance(raw_val, bool)
                or not isinstance(raw_val, (int, float))
                or not math.isfinite(raw_val)
                or raw_val < 0.0
            ):
                raise ValueError(f"{name} must be finite >= 0, got {raw_val!r}")


class AutonomousNavigator:
    def __init__(self, config: NavigationConfig | None = None) -> None:
        self._phase2 = None
        self._trot_full_forward_m_s: float | None = None
        self._config: NavigationConfig = (
            config if config is not None else NavigationConfig()
        )
        self._goal_approach: GoalApproach = GoalApproach(self._config)
        self._avoidance: WalkStopTurnAvoidance | VfhAvoidance = (
            WalkStopTurnAvoidance(self._config)
            if self._config.avoidance_phase == 1
            else VfhAvoidance(self._config)
        )
        self._billiard: BilliardSweepPolicy | None = (
            BilliardSweepPolicy(self._config)
            if isinstance(self._avoidance, VfhAvoidance)
            and self._config.use_billiard_sweep
            else None
        )
        self._state: NavState = NavState.INACTIVE
        self._motion_phase: _MotionPhase = _MotionPhase.DRIVING
        self._latched_turn_sign: int | None = None
        self._t_scan_start: float | None = None
        self._scan_is_initial: bool = False
        self._last_t_now: float | None = None
        self._last_heading: float | None = None
        self._pivot_plan: PivotPlan | None = None
        self._pivot_accumulated_rad: float = 0.0
        self._pivot_prev_yaw: float | None = None
        self._pivot_start_t: float | None = None
        self._straight_hold_yaw: float | None = None
        self._last_min_front_dist_m: float | None = None
        self._blocked_in_approach: bool = False
        self._last_cmd_fwd_m_s: float = 0.0
        self._last_cmd_turn_rad_s: float = 0.0
        self._fault_reason: str | None = None
        self._hold_until = 0.0
        self._blocked_since: float | None = None
        self._reason = ""

    @property
    def state(self) -> NavState:
        return self._state

    def set_speed_limits(self, forward: float, turn: float, *,
                         trot_full_forward_m_s: float | None = None) -> None:
        if self._state != NavState.INACTIVE:
            raise RuntimeError("Stop the task before selecting a gait")
        self._config.max_forward_m_s = forward
        self._config.max_turn_rad_s = turn
        self._trot_full_forward_m_s = trot_full_forward_m_s

    def rescan(self) -> None:
        """After a sensor interruption, discard the unverified pivot and scan again."""
        if self._phase2 is not None:
            self._phase2.rescan()
            return
        if self._state in (NavState.SEARCH, NavState.APPROACH):
            self._motion_phase = _MotionPhase.SCANNING
            self._t_scan_start = None
            self._pivot_plan = None
            self._scan_is_initial = False
            self._straight_hold_yaw = None
            self._blocked_since = None
            self._goal_approach.reset()
            self._state = NavState.SEARCH

    def reconfigure(
        self,
        *,
        avoidance_phase: int | None = None,
        enable_yaw_compensation: bool | None = None,
    ) -> None:
        if self._state != NavState.INACTIVE:
            raise RuntimeError("Cannot reconfigure AutonomousNavigator while active.")
        if avoidance_phase is not None:
            if (
                isinstance(avoidance_phase, bool)
                or not isinstance(avoidance_phase, int)
                or avoidance_phase not in (1, 2)
            ):
                raise ValueError(f"Unsupported avoidance_phase: {avoidance_phase!r}")
            if avoidance_phase != self._config.avoidance_phase:
                self._config.avoidance_phase = avoidance_phase
                self._avoidance = (
                    WalkStopTurnAvoidance(self._config)
                    if avoidance_phase == 1
                    else VfhAvoidance(self._config)
                )
                self._billiard = (
                    BilliardSweepPolicy(self._config)
                    if isinstance(self._avoidance, VfhAvoidance)
                    and self._config.use_billiard_sweep
                    else None
                )
        if enable_yaw_compensation is not None:
            if not isinstance(enable_yaw_compensation, bool):
                raise TypeError(
                    "enable_yaw_compensation must be a bool, "
                    f"got {enable_yaw_compensation!r}"
                )
            self._config.enable_yaw_compensation = enable_yaw_compensation
        self.reset()

    def reset(self) -> None:
        self._phase2 = None
        self._state = NavState.INACTIVE
        self._motion_phase = _MotionPhase.DRIVING
        self._latched_turn_sign = None
        self._t_scan_start = None
        self._scan_is_initial = False
        self._last_t_now = None
        self._last_heading = None
        self._pivot_plan = None
        self._pivot_accumulated_rad = 0.0
        self._pivot_prev_yaw = None
        self._pivot_start_t = None
        self._straight_hold_yaw = None
        self._last_min_front_dist_m = None
        self._blocked_in_approach = False
        self._last_cmd_fwd_m_s = 0.0
        self._last_cmd_turn_rad_s = 0.0
        self._fault_reason = None
        self._hold_until = 0.0
        self._blocked_since = None
        self._reason = ""
        self._goal_approach.reset()
        if self._billiard is not None:
            self._billiard.reset()

    def _scan_enabled(self) -> bool:
        return (
            self._config.scan_duration_s is not None
            and self._config.scan_duration_s > 0.0
        )

    def start(self) -> None:
        if self._state == NavState.INACTIVE:
            self._state = NavState.SEARCH
            if self._scan_enabled():
                self._motion_phase = _MotionPhase.SCANNING
                self._t_scan_start = None
                self._scan_is_initial = True
            else:
                self._motion_phase = _MotionPhase.DRIVING
                self._t_scan_start = None
                self._scan_is_initial = False

    def stop(self) -> None:
        self.reset()

    def _are_sensors_fresh(
        self, timestamps: Mapping[str, float] | None, t_now: float
    ) -> bool:
        timeout = self._config.sensor_timeout_s
        if timeout is None:
            self._fault_reason = None
            return True
        if not isinstance(timestamps, Mapping) or len(timestamps) == 0:
            self._fault_reason = "missing sensor timestamps"
            return False
        raw_t_now: Any = t_now
        if not (
            isinstance(raw_t_now, (int, float))
            and not isinstance(raw_t_now, bool)
            and math.isfinite(raw_t_now)
        ):
            self._fault_reason = f"invalid t_now ({raw_t_now!r})"
            return False

        for sensor_name, raw_ts in timestamps.items():
            ts: Any = raw_ts
            if not (
                isinstance(ts, (int, float))
                and not isinstance(ts, bool)
                and math.isfinite(ts)
            ):
                self._fault_reason = f"{sensor_name} invalid timestamp ({raw_ts!r})"
                return False
            age = float(t_now) - float(ts)
            if age < -0.05:
                self._fault_reason = f"{sensor_name} timestamp in future"
                return False
            if age > timeout:
                self._fault_reason = f"{sensor_name} stale ({age:.2f}s > {timeout:.2f}s)"
                return False
        self._fault_reason = None
        return True

    def _update_mission_state(self, goal_status: GoalStatus) -> None:
        if goal_status.goal_reached:
            self._state = NavState.GOAL_REACHED
        elif goal_status.goal_active:
            self._state = NavState.APPROACH
        else:
            self._state = NavState.SEARCH

    def _compute_target_yaw(
        self,
        odom_pose: OdomPose | None,
        goal_status: GoalStatus,
    ) -> float | None:
        if self._state == NavState.APPROACH:
            return goal_status.desired_yaw
        if (
            self._billiard is not None
            and odom_pose is not None
            and self._config.enable_yaw_compensation
        ):
            return self._billiard.get_target_yaw(odom_pose.yaw)
        return None

    def _reset_pivot_trackers(
        self,
        odom_pose: OdomPose | None = None,
        t_now: float | None = None,
    ) -> None:
        self._pivot_accumulated_rad = 0.0
        self._pivot_prev_yaw = odom_pose.yaw if odom_pose is not None else None
        self._pivot_start_t = float(t_now) if t_now is not None else None

    def _is_pivot_complete(
        self,
        point_cloud: PointCloud,
        odom_pose: OdomPose | None,
        target_yaw: float | None,
        t_now: float,
    ) -> bool:
        plan = self._pivot_plan
        if plan is None:
            return True

        if plan.target_angle_rad is not None:
            if odom_pose is not None:
                if self._pivot_prev_yaw is None:
                    self._pivot_prev_yaw = odom_pose.yaw
                    return False
                dyaw = odom_pose.yaw - self._pivot_prev_yaw
                self._pivot_accumulated_rad += (
                    math.atan2(math.sin(dyaw), math.cos(dyaw)) * plan.turn_sign
                )
                self._pivot_prev_yaw = odom_pose.yaw
                return self._pivot_accumulated_rad >= plan.target_angle_rad
            return (
                self._pivot_start_t is not None
                and (t_now - self._pivot_start_t) * self._config.max_turn_rad_s
                >= plan.target_angle_rad
            )

        if plan.target_world_yaw is not None and odom_pose is not None:
            tol = math.pi / self._config.num_sectors
            dyaw = plan.target_world_yaw - odom_pose.yaw
            yaw_err = abs(math.atan2(math.sin(dyaw), math.cos(dyaw)))
            return yaw_err <= tol

        return (
            self._avoidance.compute_drive(
                point_cloud, target_yaw, None, after_scan=False
            )
            is not None
        )

    def _record_min_front_dist(self, point_cloud: PointCloud) -> None:
        min_d = self._avoidance._min_frontal_distance(point_cloud)
        self._last_min_front_dist_m = round(min_d, 4) if math.isfinite(min_d) else None

    def _pack_output(
        self, forward_m_s: float, turn_rad_s: float, t_now: float
    ) -> MotionCommand:
        fwd_raw = float(forward_m_s) if math.isfinite(forward_m_s) else 0.0
        turn_raw = float(turn_rad_s) if math.isfinite(turn_rad_s) else 0.0
        ts = float(t_now) if math.isfinite(t_now) else 0.0
        fwd = max(0.0, min(self._config.max_forward_m_s, fwd_raw))
        turn = max(
            -self._config.max_turn_rad_s,
            min(self._config.max_turn_rad_s, turn_raw),
        )
        self._last_cmd_fwd_m_s = fwd
        self._last_cmd_turn_rad_s = turn
        return MotionCommand(
            forward_m_s=fwd,
            turn_rad_s=turn,
            timestamp=ts,
            source="AUTONOMOUS",
        )

    def step(
        self,
        point_cloud: PointCloud,
        odom_pose: OdomPose | None,
        goal_observation: GoalObservation | None,
        timestamps: Mapping[str, float] | None,
        t_now: float,
    ) -> MotionCommand:
        # 1. Inactive / terminal states
        if self._state in (
            NavState.INACTIVE,
            NavState.GOAL_REACHED,
            NavState.GOAL_BLOCKED,
            NavState.FAULT_STOP,
        ):
            return self._pack_output(0.0, 0.0, t_now)

        # 2. Optional sensor freshness watchdog
        if self._config.sensor_timeout_s is not None and not self._are_sensors_fresh(
            timestamps, t_now
        ):
            self._state = NavState.FAULT_STOP
            return self._pack_output(0.0, 0.0, t_now)
        if math.isfinite(t_now):
            self._last_t_now = float(t_now)
        if self._config.avoidance_phase == 2:
            try:
                if self._phase2 is None:
                    # Phase 1 remains available even if a Phase 2 file is missing.
                    from .phase2 import Phase2Planner
                    self._phase2 = Phase2Planner(
                        self._config, trot_full_forward_m_s=self._trot_full_forward_m_s
                    )
                v, w = self._phase2.step(point_cloud, odom_pose, goal_observation, t_now)
                self._state = self._phase2.mode
                if self._state == NavState.FAULT_STOP:
                    self._fault_reason = self._phase2.reason
                return self._pack_output(v, w, t_now)
            except Exception as exc:
                self._state = NavState.FAULT_STOP
                self._fault_reason = f"Phase 2 {type(exc).__name__} {exc}"
                self._phase2 = None
                return self._pack_output(0.0, 0.0, t_now)
        self._blocked_in_approach = False

        # 3. GoalApproach update and mission state transition
        goal_status = self._goal_approach.update(goal_observation, odom_pose, t_now)
        prev_state = self._state
        self._update_mission_state(goal_status)

        if self._state == NavState.GOAL_REACHED:
            self._record_min_front_dist(point_cloud)
            # A lidar return on the marker face is expected. Tape before the
            # marker is a boundary even when the two are only centimetres apart.
            if self._motion_phase == _MotionPhase.SCANNING and self._scan_enabled():
                if self._t_scan_start is None:
                    self._t_scan_start = t_now
                if t_now - self._t_scan_start < (self._config.scan_duration_s or 0.0):
                    self._state = NavState.APPROACH
                    return self._pack_output(0.0, 0.0, t_now)
            if (self._avoidance.tape_before_goal(point_cloud, goal_status.distance_m)
                    or (self._last_min_front_dist_m is not None
                        and self._last_min_front_dist_m < goal_status.distance_m - 0.04)):
                self._state = NavState.GOAL_BLOCKED
            return self._pack_output(0.0, 0.0, t_now)
        if self._state == NavState.APPROACH:
            self._straight_hold_yaw = None
            if self._billiard is not None:
                self._billiard.clear_heading()
            if prev_state == NavState.SEARCH:
                self._latched_turn_sign = None
                if self._motion_phase in (_MotionPhase.PIVOTING, _MotionPhase.SETTLING):
                    self._motion_phase = _MotionPhase.DRIVING
                    self._pivot_plan = None
                    self._last_heading = None
                    self._reset_pivot_trackers()

                if self._scan_enabled() and (self._last_cmd_fwd_m_s or self._last_cmd_turn_rad_s):
                    self._hold_until = t_now + self._config.settle_s
            seen = self._goal_approach.last_seen_t
            if seen is None or t_now - seen > self._config.target_hold_s:
                # A predicted marker remains visible on the map. Do not walk blind.
                if seen is not None and t_now - seen > self._config.t_lost_timeout_s:
                    self.rescan()
                self._reason = "Marker out of view, waiting to reacquire"
                return self._pack_output(0.0, 0.0, t_now)
            if t_now < self._hold_until:
                self._reason = "Marker acquired, settling before alignment"
                return self._pack_output(0.0, 0.0, t_now)
        elif prev_state == NavState.APPROACH:
            self.rescan()
        self._reason = ""
        # 4. Scan before entering the next corridor.
        eval_cloud = point_cloud
        after_post_turn_scan = False
        if self._motion_phase == _MotionPhase.SCANNING:
            self._straight_hold_yaw = None
            scan_duration = self._config.scan_duration_s
            if self._t_scan_start is None:
                self._t_scan_start = float(t_now)
                self._record_min_front_dist(point_cloud)
                return self._pack_output(0.0, 0.0, t_now)
            if (
                scan_duration is not None
                and (t_now - self._t_scan_start) < scan_duration
            ):
                self._record_min_front_dist(point_cloud)
                return self._pack_output(0.0, 0.0, t_now)
            if not self._config.odometry_shifting:
                eval_cloud = PointCloud(
                    points=point_cloud.points[
                        point_cloud.timestamps >= self._t_scan_start
                    ],
                    timestamp=point_cloud.timestamp,
                )
            after_post_turn_scan = not self._scan_is_initial
            self._t_scan_start = None
            self._scan_is_initial = False
            self._motion_phase = _MotionPhase.DRIVING

        # 5. PIVOTING
        self._record_min_front_dist(eval_cloud)
        target_yaw = self._compute_target_yaw(odom_pose, goal_status)
        if self._motion_phase == _MotionPhase.SETTLING:
            if t_now < self._hold_until:
                return self._pack_output(0.0, 0.0, t_now)
            self._motion_phase = _MotionPhase.PIVOTING
            self._reset_pivot_trackers(odom_pose, t_now)
        if self._motion_phase == _MotionPhase.PIVOTING:
            if self._config.avoidance_phase == 1 and self._avoidance.turn_obstructed(eval_cloud):
                self._fault_reason = "Obstacle or tape inside turning footprint. Reposition before restarting"
                self._state = NavState.FAULT_STOP
                return self._pack_output(0.0, 0.0, t_now)
            self._straight_hold_yaw = None
            if self._pivot_start_t is not None and self._pivot_plan is not None:
                target = self._pivot_plan.target_angle_rad
                if target is not None and t_now - self._pivot_start_t > 3.0 + 2.0 * target / self._config.max_turn_rad_s:
                    self._fault_reason = "Turn timeout. Check IMU yaw and foot traction"
                    self._state = NavState.FAULT_STOP
                    return self._pack_output(0.0, 0.0, t_now)
            if self._is_pivot_complete(eval_cloud, odom_pose, target_yaw, t_now):
                self._last_heading = None
                self._pivot_plan = None
                self._reset_pivot_trackers()
                if self._scan_enabled():
                    self._motion_phase = _MotionPhase.SCANNING
                    self._t_scan_start = float(t_now)
                    self._scan_is_initial = False
                    return self._pack_output(0.0, 0.0, t_now)
                self._motion_phase = _MotionPhase.DRIVING
                after_post_turn_scan = True
            else:
                turn_sign = (
                    self._latched_turn_sign
                    if self._latched_turn_sign is not None
                    else 1
                )
                return self._pack_output(
                    0.0, turn_sign * self._config.max_turn_rad_s, t_now
                )

        # 6. DRIVING
        in_approach = self._state == NavState.APPROACH
        straight_yaw_error: float | None = None
        if (
            self._state == NavState.SEARCH
            and self._config.enable_yaw_compensation
            and odom_pose is not None
        ):
            if self._straight_hold_yaw is None:
                self._straight_hold_yaw = odom_pose.yaw
            diff = self._straight_hold_yaw - odom_pose.yaw
            straight_yaw_error = math.atan2(math.sin(diff), math.cos(diff))
        else:
            self._straight_hold_yaw = None

        # A marker to one side takes priority over an obstacle straight ahead
        # when there is room for the robot to rotate in place.
        cfg = self._config
        if in_approach and cfg.avoidance_phase == 1 and target_yaw is not None and (
            abs(target_yaw) > math.radians(cfg.phase1_goal_align_tol_deg)
        ):
            if self._avoidance.turn_obstructed(eval_cloud):
                self._state = NavState.GOAL_BLOCKED
                self._reason = "Obstacle or tape inside turning footprint"
                return self._pack_output(0.0, 0.0, t_now)
            self._blocked_since = None
            self._reason = "Aligning with marker"
            rate = max(0.22, abs(target_yaw) * cfg.phase1_kp_turn)
            return self._pack_output(0.0, math.copysign(rate, target_yaw), t_now)
        result = self._avoidance.compute_drive(
            eval_cloud,
            target_yaw,
            self._last_heading,
            after_scan=after_post_turn_scan,
            straight_yaw_error=straight_yaw_error,
            allow_close_approach=in_approach,
        )
        if result is not None:
            cmd, chosen_heading = result
            self._latched_turn_sign = None
            self._last_heading = chosen_heading
            self._blocked_since = None
            speed = cmd.forward_m_s
            if in_approach and cfg.avoidance_phase == 1:
                remaining = goal_status.distance_m - cfg.arrival_threshold_m
                speed = min(speed, max(cfg.min_walk_m_s, remaining / 1.5))
            return self._pack_output(speed, cmd.turn_rad_s, t_now)

        self._last_heading = None
        self._straight_hold_yaw = None
        if in_approach:
            if goal_status.distance_m <= self._config.goal_blocked_arrival_m:
                self._goal_approach.mark_reached()
                self._state = NavState.GOAL_REACHED
                self._blocked_in_approach = False
            else:
                self._blocked_in_approach = True
                self._reason = "Obstacle or red boundary blocks the goal"
                if self._blocked_since is None:
                    self._blocked_since = t_now
                elif t_now - self._blocked_since >= cfg.blocked_confirm_s:
                    self._state = NavState.GOAL_BLOCKED
            return self._pack_output(0.0, 0.0, t_now)

        latched_hint = self._latched_turn_sign if after_post_turn_scan else None
        plan = self._avoidance.plan_pivot(
            eval_cloud,
            odom_pose,
            is_search_mode=(self._state == NavState.SEARCH),
            latched_sign=latched_hint,
            billiard=self._billiard,
        )
        self._pivot_plan = plan
        self._latched_turn_sign = plan.turn_sign
        self._reset_pivot_trackers(odom_pose, t_now)
        if cfg.avoidance_phase == 1 and self._scan_enabled():
            self._hold_until = t_now + cfg.settle_s
            self._motion_phase = _MotionPhase.SETTLING
            return self._pack_output(0.0, 0.0, t_now)
        self._motion_phase = _MotionPhase.PIVOTING
        return self._pack_output(
            0.0, plan.turn_sign * self._config.max_turn_rad_s, t_now
        )

    @property
    def arena_enabled(self) -> bool:
        return self._config.avoidance_phase == 2

    @property
    def arena(self) -> dict | None:
        return self._phase2.arena if self._phase2 is not None else None

    def get_debug_state(self) -> dict[str, Any]:
        state = self._state
        motion_phase = self._motion_phase
        scan_duration = self._config.scan_duration_s
        t_scan_start = self._t_scan_start
        last_t_now = self._last_t_now
        min_front = self._last_min_front_dist_m
        blocked = self._blocked_in_approach
        cmd_fwd = self._last_cmd_fwd_m_s
        cmd_turn = self._last_cmd_turn_rad_s
        fault_reason = self._fault_reason
        r_hard = float(self._config.front_edge_offset_m + self._config.hard_stop_m)

        scan_remaining = 0.0
        if (
            state in (NavState.SEARCH, NavState.APPROACH)
            and motion_phase == _MotionPhase.SCANNING
            and scan_duration is not None
            and t_scan_start is not None
            and last_t_now is not None
        ):
            raw_rem = scan_duration - (last_t_now - t_scan_start)
            scan_remaining = max(0.0, raw_rem) if math.isfinite(raw_rem) else 0.0

        dbg: dict[str, Any] = {
            "state": state.value,
            "motion_phase": motion_phase.value,
            "reason": self._reason,
            "turn_sign": self._latched_turn_sign,
            "scan_time_remaining_s": round(scan_remaining, 4),
            "min_front_dist_m": (
                round(min_front, 4)
                if (min_front is not None and math.isfinite(min_front))
                else None
            ),
            "r_hard_m": round(r_hard, 4) if math.isfinite(r_hard) else None,
            "blocked_in_approach": bool(blocked),
            "last_cmd_fwd_m_s": round(cmd_fwd, 5) if math.isfinite(cmd_fwd) else 0.0,
            "last_cmd_turn_rad_s": (
                round(cmd_turn, 5) if math.isfinite(cmd_turn) else 0.0
            ),
            "fault_reason": fault_reason,
        }
        dbg.update(self._goal_approach.get_debug_state())
        planner = self._phase2
        if planner is not None and hasattr(planner, "fp"):
            dbg.update(planner.report())
        return dbg
