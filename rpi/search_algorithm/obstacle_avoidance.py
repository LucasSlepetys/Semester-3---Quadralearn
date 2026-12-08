from __future__ import annotations

import math
import random
from dataclasses import dataclass
from typing import Any

import numpy as np

try:
    from ..contracts import OdomPose, PointCloud, PointTag
except ImportError:
    from contracts import (  # pyright: ignore[reportMissingImports]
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


def _wrap_to_pi(angle: float) -> float:
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped <= -math.pi else wrapped


@dataclass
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
        yaw = _wrap_to_pi(current_yaw)
        if self._psi_goal is None:
            self._psi_goal = yaw
        return _wrap_to_pi(self._psi_goal - yaw)

    def _is_heading_tabu(self, candidate_yaw: float) -> bool:
        half = math.radians(self._config.tabu_half_angle_deg)
        return any(
            abs(_wrap_to_pi(candidate_yaw - h)) <= half for h in self._tabu_headings
        )

    def trigger_bounce(
        self, current_yaw: float, latched_sign: int | None
    ) -> tuple[int, float]:
        yaw = _wrap_to_pi(current_yaw)
        if self._config.tabu_history_size > 0:
            self._tabu_headings.append(_wrap_to_pi(yaw + math.pi))
            self._tabu_headings = self._tabu_headings[
                -self._config.tabu_history_size :
            ]

        bounce_rad = math.radians(self._config.billiard_bounce_deg)
        cand_left = _wrap_to_pi(yaw + bounce_rad)
        cand_right = _wrap_to_pi(yaw - bounce_rad)

        if latched_sign is not None:
            sign = 1 if latched_sign > 0 else -1
            chosen = cand_left if sign > 0 else cand_right
        elif self._is_heading_tabu(cand_left) and not self._is_heading_tabu(
            cand_right
        ):
            chosen, sign = cand_right, -1
        else:
            chosen, sign = cand_left, 1

        self._psi_goal = chosen
        return sign, chosen

    def get_debug_state(self) -> dict[str, Any]:
        return {
            "psi_goal": self._psi_goal,
            "tabu_headings": list(self._tabu_headings),
        }


class _BaseAvoidance:
    def __init__(self, config: Any) -> None:
        self._config = config

    def _clamp_command(
        self, forward_m_s: float, turn_rad_s: float
    ) -> AvoidanceCommand:
        fwd_raw = float(forward_m_s) if math.isfinite(forward_m_s) else 0.0
        turn_raw = float(turn_rad_s) if math.isfinite(turn_rad_s) else 0.0
        return AvoidanceCommand(
            forward_m_s=max(0.0, min(self._config.max_forward_m_s, fwd_raw)),
            turn_rad_s=max(
                -self._config.max_turn_rad_s,
                min(self._config.max_turn_rad_s, turn_raw),
            ),
        )

    def _has_frontal_hard_stop(self, point_cloud: PointCloud) -> bool:
        if len(point_cloud) == 0:
            return False
        pts = point_cloud.points
        x = pts[:, 0]
        y = pts[:, 1]
        tags = pts[:, 2]
        r_safe = self._config.robot_half_width_m + self._config.safety_margin_m
        r_hard_stop = self._config.front_edge_offset_m + self._config.hard_stop_m
        mask = (
            ((tags == float(PointTag.OBSTACLE)) | (tags == float(PointTag.BOUNDARY)))
            & np.isfinite(x)
            & np.isfinite(y)
            & (x >= 0.0)
            & (np.abs(y) <= r_safe)
            & (np.hypot(x, y) <= r_hard_stop)
        )
        return bool(np.any(mask))

    def _min_frontal_distance(self, point_cloud: PointCloud) -> float:
        if len(point_cloud) == 0:
            return math.inf
        pts = point_cloud.points
        x = pts[:, 0]
        y = pts[:, 1]
        tags = pts[:, 2]
        r_safe = self._config.robot_half_width_m + self._config.safety_margin_m
        mask = (
            ((tags == float(PointTag.OBSTACLE)) | (tags == float(PointTag.BOUNDARY)))
            & np.isfinite(x)
            & np.isfinite(y)
            & (x >= 0.0)
            & (np.abs(y) <= r_safe)
        )
        if not np.any(mask):
            return math.inf
        return float(np.min(np.hypot(x[mask], y[mask])))

    def _choose_open_side_sign(self, point_cloud: PointCloud) -> int:
        left = math.inf
        right = math.inf
        if len(point_cloud) > 0:
            pts = point_cloud.points
            x = pts[:, 0]
            y = pts[:, 1]
            tags = pts[:, 2]
            valid = (
                ((tags == float(PointTag.OBSTACLE)) | (tags == float(PointTag.BOUNDARY)))
                & np.isfinite(x)
                & np.isfinite(y)
                & (x >= 0.0)
            )
            left_mask = valid & (y > 0.0)
            right_mask = valid & (y < 0.0)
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
    ) -> tuple[AvoidanceCommand, float | None] | None:
        del prev_heading
        if self._has_frontal_hard_stop(point_cloud):
            return None

        r_hard = self._config.front_edge_offset_m + self._config.hard_stop_m
        r_stop = self._config.front_edge_offset_m + self._config.phase1_stop_dist_m
        r_resume = self._config.front_edge_offset_m + self._config.phase1_resume_dist_m
        min_dist = self._min_frontal_distance(point_cloud)

        if min_dist <= r_hard:
            return None

        if after_scan and min_dist < max(r_hard, r_resume):
            return None

        if self._config.phase1_gradual_slowdown:
            if min_dist >= r_stop:
                forward_speed = self._config.max_forward_m_s
            elif r_stop <= r_hard:
                return None
            else:
                scale = max(0.0, min(1.0, (min_dist - r_hard) / (r_stop - r_hard)))
                forward_speed = self._config.max_forward_m_s * scale
        else:
            if not after_scan and min_dist <= max(r_stop, r_hard):
                return None
            forward_speed = self._config.max_forward_m_s

        if target_yaw is None or not math.isfinite(target_yaw):
            turn_rad_s = 0.0
        else:
            wrapped_yaw = _wrap_to_pi(target_yaw)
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
        angle = math.radians(
            random.uniform(
                self._config.phase1_min_turn_deg,
                self._config.phase1_max_turn_deg,
            )
        )
        return PivotPlan(
            turn_sign=turn_sign,
            target_angle_rad=angle,
            target_world_yaw=None,
        )


class VfhAvoidance(_BaseAvoidance):
    def __init__(self, config: Any) -> None:
        raw_n: Any = config.num_sectors
        if isinstance(raw_n, bool) or not isinstance(raw_n, int) or raw_n <= 0:
            raise ValueError(f"num_sectors must be > 0, got {raw_n!r}")
        super().__init__(config)

    def _filter_range_gate(self, point_cloud: PointCloud) -> PointCloud:
        if len(point_cloud) == 0:
            return PointCloud.empty(point_cloud.timestamp)
        pts = point_cloud.points
        x = pts[:, 0]
        y = pts[:, 1]
        tags = pts[:, 2]
        r_max = self._config.front_edge_offset_m + self._config.range_gate_m
        mask = (
            ((tags == float(PointTag.OBSTACLE)) | (tags == float(PointTag.BOUNDARY)))
            & np.isfinite(x)
            & np.isfinite(y)
            & (x >= 0.0)
            & (np.hypot(x, y) <= r_max)
        )
        return PointCloud(points=pts[mask], timestamp=point_cloud.timestamp)

    def _build_blocked_sectors(self, range_gated: PointCloud) -> list[bool]:
        n = self._config.num_sectors
        half_pi = 0.5 * math.pi
        sector_w = math.pi / n
        r_safe = self._config.robot_half_width_m + self._config.safety_margin_m

        blocked = [False] * n
        for row in range_gated.points:
            x = float(row[0])
            y = float(row[1])
            tag = float(row[2])
            if tag not in (float(PointTag.OBSTACLE), float(PointTag.BOUNDARY)):
                continue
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

        wrapped_target = _wrap_to_pi(target_yaw)
        if abs(wrapped_target) <= fov_rad + 1e-9:
            target_idx = min(
                n - 1, max(0, int((wrapped_target + half_pi) / sector_w))
            )
            if target_idx in free_sectors:
                candidates.append(wrapped_target)

        return min(
            candidates,
            key=lambda th: (
                self._config.w_target * abs(_wrap_to_pi(th - wrapped_target))
                + (
                    self._config.w_prev * abs(_wrap_to_pi(th - prev_heading))
                    if prev_heading is not None
                    else 0.0
                )
            ),
        )

    def _compute_tapered_velocity(
        self,
        range_gated: PointCloud,
        best_heading: float,
    ) -> AvoidanceCommand:
        r_safe = self._config.robot_half_width_m + self._config.safety_margin_m
        r_hard_stop = self._config.front_edge_offset_m + self._config.hard_stop_m
        r_max = self._config.front_edge_offset_m + self._config.range_gate_m

        d_front = math.inf
        if len(range_gated) > 0:
            pts = range_gated.points
            x = pts[:, 0]
            y = pts[:, 1]
            tags = pts[:, 2]
            mask = (
                ((tags == float(PointTag.OBSTACLE)) | (tags == float(PointTag.BOUNDARY)))
                & np.isfinite(x)
                & np.isfinite(y)
                & (np.abs(y) <= r_safe)
            )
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
    ) -> tuple[AvoidanceCommand, float | None] | None:
        del after_scan
        if self._has_frontal_hard_stop(point_cloud):
            return None

        range_gated = self._filter_range_gate(point_cloud)
        blocked = self._build_blocked_sectors(range_gated)
        free_sectors = self._find_valid_free_sectors(blocked)
        if not free_sectors:
            return None

        effective_target = (
            0.0
            if target_yaw is None or not math.isfinite(target_yaw)
            else _wrap_to_pi(target_yaw)
        )
        best_heading = self._select_best_heading(
            free_sectors, effective_target, prev_heading
        )
        if best_heading is None:
            return None

        cmd = self._compute_tapered_velocity(range_gated, best_heading)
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
        if not self._config.memory_enabled:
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
