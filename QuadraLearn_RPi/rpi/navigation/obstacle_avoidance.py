from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np

try:
    from ..contracts import OdomPose, PointCloud, PointTag
except ImportError:
    from rpi.contracts import (  # pyright: ignore[reportMissingImports]
        OdomPose,
        PointCloud,
        PointTag,
    )

__all__ = [
    "AvoidanceCommand",
    "BilliardSweepPolicy",
    "PivotPlan",
    "VfhAvoidance",
    "WalkStopTurnAvoidance",
]


@dataclass(frozen=True)
class AvoidanceCommand:
    forward_m_s: float
    turn_rad_s: float


@dataclass(frozen=True)
class PivotPlan:
    turn_sign: int
    target_angle_rad: float | None = None
    target_world_yaw: float | None = None


class BilliardSweepPolicy:
    def __init__(self, config: Any) -> None:
        self._config = config
        self._psi_goal: float | None = None
        self._tabu_headings: list[float] = []

    def reset(self) -> None:
        self._psi_goal = None
        self._tabu_headings = []

    def clear_heading(self) -> None:
        self._psi_goal = None

    def get_target_yaw(self, current_yaw: float) -> float:
        yaw = math.atan2(math.sin(current_yaw), math.cos(current_yaw))
        if self._psi_goal is None:
            self._psi_goal = yaw
        diff = self._psi_goal - yaw
        return math.atan2(math.sin(diff), math.cos(diff))

    def _is_heading_tabu(self, candidate_yaw: float) -> bool:
        half = math.radians(self._config.tabu_half_angle_deg)
        return any(
            abs(math.atan2(math.sin(candidate_yaw - h), math.cos(candidate_yaw - h)))
            <= half
            for h in self._tabu_headings
        )

    def trigger_bounce(
        self, current_yaw: float, latched_sign: int | None
    ) -> tuple[int, float]:
        yaw = math.atan2(math.sin(current_yaw), math.cos(current_yaw))
        if self._config.tabu_history_size > 0:
            back = yaw + math.pi
            self._tabu_headings.append(math.atan2(math.sin(back), math.cos(back)))
            self._tabu_headings = self._tabu_headings[-self._config.tabu_history_size :]

        bounce_rad = math.radians(self._config.billiard_bounce_deg)
        left_raw = yaw + bounce_rad
        right_raw = yaw - bounce_rad
        cand_left = math.atan2(math.sin(left_raw), math.cos(left_raw))
        cand_right = math.atan2(math.sin(right_raw), math.cos(right_raw))

        if latched_sign is not None:
            sign = 1 if latched_sign > 0 else -1
            chosen = cand_left if sign > 0 else cand_right
        elif self._is_heading_tabu(cand_left) and not self._is_heading_tabu(cand_right):
            chosen, sign = cand_right, -1
        else:
            chosen, sign = cand_left, 1

        self._psi_goal = chosen
        return sign, chosen


class _BaseAvoidance:
    def __init__(self, config: Any) -> None:
        self._config = config

    @staticmethod
    def _wrap_pi(angle_rad: float) -> float:
        return math.atan2(math.sin(angle_rad), math.cos(angle_rad))

    def _compute_yaw_compensation(self, yaw_error_rad: float | None) -> float:
        if (
            not getattr(self._config, "enable_yaw_compensation", True)
            or yaw_error_rad is None
            or not math.isfinite(yaw_error_rad)
        ):
            return 0.0
        err = self._wrap_pi(yaw_error_rad)
        limit = min(
            float(getattr(self._config, "max_yaw_correction_rad_s", 0.045)),
            float(self._config.max_turn_rad_s),
        )
        raw = float(getattr(self._config, "yaw_kp", 0.5)) * err
        return max(-limit, min(limit, raw))

    def _clamp_command(self, forward_m_s: float, turn_rad_s: float) -> AvoidanceCommand:
        fwd_raw = float(forward_m_s) if math.isfinite(forward_m_s) else 0.0
        turn_raw = float(turn_rad_s) if math.isfinite(turn_rad_s) else 0.0
        return AvoidanceCommand(
            forward_m_s=max(0.0, min(self._config.max_forward_m_s, fwd_raw)),
            turn_rad_s=max(
                -self._config.max_turn_rad_s,
                min(self._config.max_turn_rad_s, turn_raw),
            ),
        )

    def _min_frontal_distance(self, point_cloud: PointCloud) -> float:
        if len(point_cloud) == 0:
            return math.inf
        xy = point_cloud.xy
        x = xy[:, 0]
        y = xy[:, 1]
        r_safe = self._config.robot_half_width_m + self._config.safety_margin_m
        min_x = float(getattr(self._config, "min_front_x_m", 0.0))
        mask = (x >= min_x) & (np.abs(y) <= r_safe)
        if not np.any(mask):
            return math.inf
        return float(np.min(x[mask]))  # clearance along the travel axis, including corners

    def tape_before_goal(self, point_cloud: PointCloud, distance_m: float) -> bool:
        cfg = self._config
        x, y = point_cloud.xy.T
        return bool(np.any((point_cloud.tags == PointTag.BOUNDARY)
                           & (x >= cfg.min_front_x_m) & (x < distance_m)
                           & (np.abs(y) <= cfg.robot_half_width_m + cfg.safety_margin_m)))

    def turn_obstructed(self, point_cloud: PointCloud) -> bool:
        """Check the swept body and foot envelope, including points to the sides."""
        cfg = self._config
        radius = math.hypot(cfg.front_edge_offset_m, cfg.robot_half_width_m) + cfg.safety_margin_m
        xy = point_cloud.xy
        return bool(np.any(xy[:, 0] ** 2 + xy[:, 1] ** 2 <= radius ** 2))

    def _choose_open_side_sign(self, point_cloud: PointCloud) -> int:
        left = math.inf
        right = math.inf
        if len(point_cloud) > 0:
            xy = point_cloud.xy
            x = xy[:, 0]
            y = xy[:, 1]
            front = x >= 0.0
            left_mask = front & (y > 0.0)
            right_mask = front & (y < 0.0)
            if np.any(left_mask):
                left = float(np.min(np.hypot(x[left_mask], y[left_mask])))
            if np.any(right_mask):
                right = float(np.min(np.hypot(x[right_mask], y[right_mask])))
        return -1 if right > left else 1

    def compute_drive(
        self,
        point_cloud: PointCloud,
        target_yaw: float | None,
        prev_heading: float | None,
        *,
        after_scan: bool = False,
        straight_yaw_error: float | None = None,
        allow_close_approach: bool = False,
    ) -> tuple[AvoidanceCommand, float | None] | None:
        raise NotImplementedError

    def plan_pivot(
        self,
        point_cloud: PointCloud,
        odom_pose: OdomPose | None,
        *,
        is_search_mode: bool,
        latched_sign: int | None,
        billiard: BilliardSweepPolicy | None,
    ) -> PivotPlan:
        raise NotImplementedError


class WalkStopTurnAvoidance(_BaseAvoidance):
    def compute_drive(
        self,
        point_cloud: PointCloud,
        target_yaw: float | None,
        prev_heading: float | None,
        *,
        after_scan: bool = False,
        straight_yaw_error: float | None = None,
        allow_close_approach: bool = False,
    ) -> tuple[AvoidanceCommand, float | None] | None:
        del prev_heading
        r_hard = self._config.front_edge_offset_m + self._config.hard_stop_m
        r_stop = self._config.front_edge_offset_m + self._config.phase1_stop_dist_m
        r_resume = self._config.front_edge_offset_m + self._config.phase1_resume_dist_m
        min_dist = self._min_frontal_distance(point_cloud)

        # Brake before the front edge reaches a hit. Allow for one pan across
        # the corridor, UART traffic and the last 300 ms diagonal. Below the
        # useful step speed stop instead of taking ever smaller steps in place.
        stop = max(r_hard, r_stop)
        if min_dist <= stop or (after_scan and not allow_close_approach and min_dist < r_resume):
            return None
        forward_speed = self._config.max_forward_m_s
        if self._config.phase1_gradual_slowdown:
            clearance = min_dist - r_hard
            forward_speed = min(forward_speed, clearance / self._config.braking_horizon_s)
            if forward_speed < min(self._config.min_walk_m_s, self._config.max_forward_m_s):
                return None
        if target_yaw is None or not math.isfinite(target_yaw):
            turn_rad_s = self._compute_yaw_compensation(straight_yaw_error)
        else:
            wrapped_yaw = self._wrap_pi(target_yaw)
            align_tol_rad = math.radians(self._config.phase1_goal_align_tol_deg)
            turn_rad_s = self._config.phase1_kp_turn * wrapped_yaw
            if abs(wrapped_yaw) > align_tol_rad:
                forward_speed = 0.0

        return self._clamp_command(forward_speed, turn_rad_s), None

    def plan_pivot(
        self,
        point_cloud: PointCloud,
        odom_pose: OdomPose | None,
        *,
        is_search_mode: bool,
        latched_sign: int | None,
        billiard: BilliardSweepPolicy | None,
    ) -> PivotPlan:
        del odom_pose, is_search_mode, billiard
        turn_sign = (
            (1 if latched_sign > 0 else -1)
            if latched_sign is not None
            else self._choose_open_side_sign(point_cloud)
        )
        # One bounded increment. The navigator scans again before continuing
        # in the same direction. Do not bounce back to the original heading.
        angle = math.radians(min(self._config.phase1_max_turn_deg,
                                 max(self._config.phase1_min_turn_deg, 55.0)))
        return PivotPlan(
            turn_sign=turn_sign,
            target_angle_rad=angle,
            target_world_yaw=None,
        )


class VfhAvoidance(_BaseAvoidance):
    def _filter_range_gate(self, point_cloud: PointCloud) -> np.ndarray:
        if len(point_cloud) == 0:
            return np.empty((0, 2), dtype=np.float64)
        xy = point_cloud.xy
        x = xy[:, 0]
        y = xy[:, 1]
        r_max = self._config.front_edge_offset_m + self._config.range_gate_m
        r_safe = self._config.robot_half_width_m + self._config.safety_margin_m
        min_x = float(getattr(self._config, "min_front_x_m", 0.0))
        under_chassis = (x < min_x) & (np.abs(y) <= r_safe)
        mask = (x >= 0.0) & (~under_chassis) & (np.hypot(x, y) <= r_max)
        return xy[mask]

    def _build_blocked_sectors(self, range_gated_xy: np.ndarray) -> list[bool]:
        n = self._config.num_sectors
        half_pi = 0.5 * math.pi
        sector_w = math.pi / n
        r_safe = self._config.robot_half_width_m + self._config.safety_margin_m

        blocked = [False] * n
        for row in range_gated_xy:
            x = float(row[0])
            y = float(row[1])
            d = math.hypot(x, y)
            phi = math.atan2(y, x)
            alpha = math.asin(min(1.0, r_safe / d)) if d > r_safe else half_pi
            b_lo = max(-half_pi, phi - alpha)
            b_hi = min(half_pi, phi + alpha)
            i_lo = max(0, math.floor((b_lo + half_pi + 1e-12) / sector_w))
            i_hi = min(n, math.ceil((b_hi + half_pi - 1e-12) / sector_w))
            if i_lo < i_hi:
                blocked[i_lo:i_hi] = [True] * (i_hi - i_lo)
        return blocked

    def _find_valid_free_sectors(self, blocked: list[bool]) -> list[int]:
        n = len(blocked)
        sector_deg = 180.0 / n
        free_sectors: list[int] = []
        run: list[int] = []
        for i, is_blocked in enumerate(blocked):
            if not is_blocked:
                run.append(i)
            else:
                if len(run) * sector_deg >= self._config.min_valley_deg - 1e-9:
                    free_sectors.extend(run)
                run = []
        if len(run) * sector_deg >= self._config.min_valley_deg - 1e-9:
            free_sectors.extend(run)
        return free_sectors

    def _select_best_heading(
        self,
        free_sectors: list[int],
        target_yaw: float,
        prev_heading: float | None,
    ) -> float | None:
        n = self._config.num_sectors
        half_pi = 0.5 * math.pi
        sector_w = math.pi / n
        fov_rad = min(half_pi, math.radians(self._config.dead_end_fov_deg))

        candidates = [
            ang
            for idx in free_sectors
            if abs(ang := -half_pi + (idx + 0.5) * sector_w) <= fov_rad + 1e-9
        ]
        if not candidates:
            return None

        wrapped_target = math.atan2(math.sin(target_yaw), math.cos(target_yaw))
        if abs(wrapped_target) <= fov_rad + 1e-9:
            target_idx = min(n - 1, max(0, int((wrapped_target + half_pi) / sector_w)))
            if target_idx in free_sectors:
                candidates.append(wrapped_target)

        return min(
            candidates,
            key=lambda th: (
                self._config.w_target
                * abs(
                    math.atan2(
                        math.sin(th - wrapped_target),
                        math.cos(th - wrapped_target),
                    )
                )
                + (
                    self._config.w_prev
                    * abs(
                        math.atan2(
                            math.sin(th - prev_heading),
                            math.cos(th - prev_heading),
                        )
                    )
                    if prev_heading is not None
                    else 0.0
                )
            ),
        )

    def _compute_tapered_velocity(
        self,
        range_gated_xy: np.ndarray,
        best_heading: float,
    ) -> AvoidanceCommand:
        r_safe = self._config.robot_half_width_m + self._config.safety_margin_m
        r_hard_stop = self._config.front_edge_offset_m + self._config.hard_stop_m
        r_max = self._config.front_edge_offset_m + self._config.range_gate_m

        d_front = math.inf
        if len(range_gated_xy) > 0:
            x = range_gated_xy[:, 0]
            y = range_gated_xy[:, 1]
            min_x = float(getattr(self._config, "min_front_x_m", 0.0))
            mask = (x >= min_x) & (np.abs(y) <= r_safe)
            if np.any(mask):
                d_front = float(np.min(np.hypot(x[mask], y[mask])))
        denom_d = r_max - r_hard_stop
        s_dist = (
            max(0.0, min(1.0, (d_front - r_hard_stop) / denom_d))
            if denom_d > 0.0
            else (1.0 if d_front > r_hard_stop else 0.0)
        )
        theta_max = math.radians(self._config.max_walk_steer_deg)
        s_turn = (
            max(0.0, min(1.0, 1.0 - abs(best_heading) / theta_max))
            if theta_max > 0.0
            else 0.0
        )
        return self._clamp_command(
            self._config.max_forward_m_s * s_dist * s_turn,
            self._config.kp_turn * best_heading,
        )

    def compute_drive(
        self,
        point_cloud: PointCloud,
        target_yaw: float | None,
        prev_heading: float | None,
        *,
        after_scan: bool = False,
        straight_yaw_error: float | None = None,
        allow_close_approach: bool = False,
    ) -> tuple[AvoidanceCommand, float | None] | None:
        del after_scan
        r_hard = self._config.front_edge_offset_m + self._config.hard_stop_m
        if self._min_frontal_distance(point_cloud) <= r_hard:
            return None

        range_gated_xy = self._filter_range_gate(point_cloud)
        blocked = self._build_blocked_sectors(range_gated_xy)
        free_sectors = self._find_valid_free_sectors(blocked)

        is_straight = target_yaw is None or not math.isfinite(target_yaw)
        effective_target = 0.0 if is_straight else self._wrap_pi(target_yaw)  # type: ignore[arg-type]

        best_heading = (
            self._select_best_heading(free_sectors, effective_target, prev_heading)
            if free_sectors
            else None
        )
        if best_heading is None:
            if allow_close_approach:
                cmd = self._compute_tapered_velocity(range_gated_xy, effective_target)
                return cmd, effective_target
            return None

        cmd = self._compute_tapered_velocity(range_gated_xy, best_heading)
        if is_straight and abs(best_heading) <= 1e-6:
            turn_cmd = self._compute_yaw_compensation(straight_yaw_error)
            cmd = self._clamp_command(cmd.forward_m_s, turn_cmd)
        return cmd, best_heading

    def plan_pivot(
        self,
        point_cloud: PointCloud,
        odom_pose: OdomPose | None,
        *,
        is_search_mode: bool,
        latched_sign: int | None,
        billiard: BilliardSweepPolicy | None,
    ) -> PivotPlan:
        if is_search_mode and billiard is not None and odom_pose is not None:
            sign, target_world_yaw = billiard.trigger_bounce(
                odom_pose.yaw, latched_sign
            )
            return PivotPlan(
                turn_sign=sign,
                target_angle_rad=None,
                target_world_yaw=target_world_yaw,
            )

        turn_sign = (
            (1 if latched_sign > 0 else -1)
            if latched_sign is not None
            else self._choose_open_side_sign(point_cloud)
        )
        if not self._config.odometry_shifting or odom_pose is None:
            return PivotPlan(
                turn_sign=turn_sign,
                target_angle_rad=math.radians(self._config.vfh_blind_pivot_step_deg),
                target_world_yaw=None,
            )
        return PivotPlan(
            turn_sign=turn_sign,
            target_angle_rad=None,
            target_world_yaw=None,
        )
