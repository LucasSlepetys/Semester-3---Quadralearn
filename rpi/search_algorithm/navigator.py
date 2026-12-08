from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from enum import Enum
from typing import Any, TypeGuard

try:
    from ..contracts import GoalObservation, OdomPose, PointCloud
except ImportError:
    from contracts import (  # pyright: ignore[reportMissingImports]
        GoalObservation,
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
    from goal_approach import (  # pyright: ignore[reportMissingImports]
        GoalApproach,
        GoalStatus,
    )
    from obstacle_avoidance import (  # pyright: ignore[reportMissingImports]
        BilliardSweepPolicy,
        PivotPlan,
        VfhAvoidance,
        WalkStopTurnAvoidance,
    )

# only things meant to be imported from navigator.py (from navigator import *)
__all__ = ["AutonomousNavigator", "NavState", "NavStepOutput", "NavigationConfig"]


def _is_finite_number(value: Any) -> TypeGuard[int | float]:
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
    )


def _wrap_to_pi(angle: float) -> float:
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped <= -math.pi else wrapped


class NavState(Enum):
    INACTIVE = "INACTIVE"
    SEARCH = "SEARCH"
    APPROACH = "APPROACH"
    GOAL_REACHED = "GOAL_REACHED"
    FAULT_STOP = "FAULT_STOP"


class _MotionPhase(Enum):
    DRIVING = "DRIVING"
    PIVOTING = "PIVOTING"
    SCANNING = "SCANNING"


@dataclass
class NavigationConfig:
    # General
    max_forward_m_s: float = 0.05
    max_turn_rad_s: float = 0.2618
    robot_half_width_m: float = 0.12
    front_edge_offset_m: float = 0.0
    sensor_timeout_s: float | None = 0.50
    # Goal Approach
    entry_debounce_frames: int | None = 3
    t_lost_timeout_s: float = 3.5
    cam_blind_trigger_m: float = 0.27
    arrival_threshold_m: float = 0.05
    # Shared Avoidance
    avoidance_phase: int = 1
    scan_duration_s: float | None = 2.0
    hard_stop_m: float = 0.25
    safety_margin_m: float = 0.04
    memory_enabled: bool = True
    # Phase 1
    phase1_stop_dist_m: float = 0.35
    phase1_resume_dist_m: float = 0.45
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


@dataclass
class NavStepOutput:
    source: str = "AUTONOMOUS"
    forward_m_s: float = 0.0
    turn_rad_s: float = 0.0
    timestamp: float = 0.0
    status: NavState = NavState.INACTIVE


def _create_avoidance_module(
    config: NavigationConfig,
) -> WalkStopTurnAvoidance | VfhAvoidance:
    if config.avoidance_phase == 1:
        return WalkStopTurnAvoidance(config)
    return VfhAvoidance(config)


class AutonomousNavigator:
    def __init__(self, config: NavigationConfig | None = None) -> None:
        cfg = config if config is not None else NavigationConfig()
        raw_phase: Any = cfg.avoidance_phase
        if (
            isinstance(raw_phase, bool)
            or not isinstance(raw_phase, int)
            or raw_phase not in (1, 2)
        ):
            raise ValueError(f"Unsupported avoidance_phase: {raw_phase!r}")

        raw_sectors: Any = cfg.num_sectors
        if (
            isinstance(raw_sectors, bool)
            or not isinstance(raw_sectors, int)
            or raw_sectors <= 0
        ):
            raise ValueError(f"num_sectors must be > 0, got {raw_sectors!r}")

        if cfg.sensor_timeout_s is not None and (
            not _is_finite_number(cfg.sensor_timeout_s) or cfg.sensor_timeout_s < 0.0
        ):
            raise ValueError(
                "sensor_timeout_s must be finite >= 0 or None, "
                f"got {cfg.sensor_timeout_s!r}"
            )

        raw_debounce: Any = cfg.entry_debounce_frames
        if raw_debounce is not None and (
            isinstance(raw_debounce, bool) or not isinstance(raw_debounce, int)
        ):
            raise ValueError(
                f"entry_debounce_frames must be an int or None, got {raw_debounce!r}"
            )

        if cfg.scan_duration_s is not None and not _is_finite_number(
            cfg.scan_duration_s
        ):
            raise ValueError(
                f"scan_duration_s must be finite or None, got {cfg.scan_duration_s!r}"
            )

        self._config: NavigationConfig = cfg
        self._goal_approach: GoalApproach = GoalApproach(self._config)
        self._avoidance: WalkStopTurnAvoidance | VfhAvoidance = (
            _create_avoidance_module(self._config)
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

    def reset(self) -> None:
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
            return True
        if (
            not isinstance(timestamps, Mapping)
            or len(timestamps) == 0
            or not _is_finite_number(t_now)
        ):
            return False

        for ts in timestamps.values():
            if not _is_finite_number(ts) or (t_now - ts) > timeout:
                return False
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
        if self._billiard is not None and odom_pose is not None:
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
                self._pivot_accumulated_rad += (
                    _wrap_to_pi(odom_pose.yaw - self._pivot_prev_yaw) * plan.turn_sign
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
            yaw_err = abs(_wrap_to_pi(plan.target_world_yaw - odom_pose.yaw))
            return yaw_err <= tol

        return (
            self._avoidance.compute_drive(
                point_cloud, target_yaw, None, after_scan=False
            )
            is not None
        )

    def _pack_output(
        self, forward_m_s: float, turn_rad_s: float, t_now: float
    ) -> NavStepOutput:
        fwd_raw = float(forward_m_s) if _is_finite_number(forward_m_s) else 0.0
        turn_raw = float(turn_rad_s) if _is_finite_number(turn_rad_s) else 0.0
        ts = float(t_now) if _is_finite_number(t_now) else 0.0
        fwd = max(0.0, min(self._config.max_forward_m_s, fwd_raw))
        turn = max(
            -self._config.max_turn_rad_s,
            min(self._config.max_turn_rad_s, turn_raw),
        )
        return NavStepOutput(
            source="AUTONOMOUS",
            forward_m_s=fwd,
            turn_rad_s=turn,
            timestamp=ts,
            status=self._state,
        )

    def step(
        self,
        point_cloud: PointCloud,
        odom_pose: OdomPose | None,
        goal_observation: GoalObservation | None,
        timestamps: Mapping[str, float] | None,
        t_now: float,
    ) -> NavStepOutput:
        # 1. Inactive / terminal states
        if self._state in (
            NavState.INACTIVE,
            NavState.GOAL_REACHED,
            NavState.FAULT_STOP,
        ):
            return self._pack_output(0.0, 0.0, t_now)

        # 2. Optional sensor freshness watchdog
        if self._config.sensor_timeout_s is not None and not self._are_sensors_fresh(
            timestamps, t_now
        ):
            self._state = NavState.FAULT_STOP
            return self._pack_output(0.0, 0.0, t_now)
        if _is_finite_number(t_now):
            self._last_t_now = float(t_now)

        # 3. GoalApproach update and mission state transition
        goal_status = self._goal_approach.update(goal_observation, odom_pose, t_now)
        prev_state = self._state
        self._update_mission_state(goal_status)

        if self._state == NavState.GOAL_REACHED:
            return self._pack_output(0.0, 0.0, t_now)
        if self._state == NavState.APPROACH:
            if self._billiard is not None:
                self._billiard.clear_heading()
            if prev_state == NavState.SEARCH:
                self._latched_turn_sign = None
                if self._motion_phase == _MotionPhase.PIVOTING:
                    self._motion_phase = _MotionPhase.DRIVING
                    self._pivot_plan = None
                    self._last_heading = None
                    self._reset_pivot_trackers()

        # 4. SCANNING
        eval_cloud = point_cloud
        after_post_turn_scan = False
        if self._motion_phase == _MotionPhase.SCANNING:
            scan_duration = self._config.scan_duration_s
            if self._t_scan_start is None:
                self._t_scan_start = float(t_now)
                return self._pack_output(0.0, 0.0, t_now)
            if (
                scan_duration is not None
                and (t_now - self._t_scan_start) < scan_duration
            ):
                return self._pack_output(0.0, 0.0, t_now)
            if not self._config.memory_enabled:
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
        target_yaw = self._compute_target_yaw(odom_pose, goal_status)
        if self._motion_phase == _MotionPhase.PIVOTING:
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
        result = self._avoidance.compute_drive(
            eval_cloud,
            target_yaw,
            self._last_heading,
            after_scan=after_post_turn_scan,
        )
        if result is not None:
            cmd, chosen_heading = result
            self._latched_turn_sign = None
            self._last_heading = chosen_heading
            return self._pack_output(cmd.forward_m_s, cmd.turn_rad_s, t_now)

        self._last_heading = None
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
        self._motion_phase = _MotionPhase.PIVOTING
        return self._pack_output(
            0.0, plan.turn_sign * self._config.max_turn_rad_s, t_now
        )

    def get_debug_state(self) -> dict[str, Any]:
        scan_remaining = 0.0
        scan_duration = self._config.scan_duration_s
        if (
            self._motion_phase == _MotionPhase.SCANNING
            and scan_duration is not None
            and self._t_scan_start is not None
            and self._last_t_now is not None
        ):
            scan_remaining = max(
                0.0,
                scan_duration - (self._last_t_now - self._t_scan_start),
            )
        return {
            "state": self._state.value,
            "motion_phase": self._motion_phase.value,
            "avoidance_phase": self._config.avoidance_phase,
            "latched_turn_sign": self._latched_turn_sign,
            "scan_time_remaining_s": scan_remaining,
            "last_heading": self._last_heading,
            "pivot_target_world_yaw": (
                self._pivot_plan.target_world_yaw
                if self._pivot_plan is not None
                else None
            ),
            "pivot_target_angle_rad": (
                self._pivot_plan.target_angle_rad
                if self._pivot_plan is not None
                else None
            ),
            "goal_approach": self._goal_approach.get_debug_state(),
            "billiard_sweep": (
                self._billiard.get_debug_state() if self._billiard is not None else None
            ),
        }
