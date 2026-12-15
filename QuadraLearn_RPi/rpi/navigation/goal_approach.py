from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

try:
    from ..contracts import GoalObservation, OdomPose
except ImportError:
    from rpi.contracts import (  # pyright: ignore[reportMissingImports]
        GoalObservation,
        OdomPose,
    )

__all__ = ["GoalApproach", "GoalStatus"]


@dataclass(frozen=True)
class GoalStatus:
    goal_active: bool
    goal_reached: bool
    desired_yaw: float
    distance_m: float


class GoalApproach:
    def __init__(self, config: Any) -> None:
        self._config = config
        self._goal_active: bool = False
        self._goal_reached: bool = False
        self._in_blind_zone: bool = False
        self._gx: float = 0.0
        self._gy: float = 0.0
        self._debounce_count: int = 0
        self._last_cam_t: float | None = None
        self._last_seen_t: float | None = None
        self._marker_id: int | None = None
        self._prev_odom: OdomPose | None = None

    def reset(self) -> None:
        self._goal_active = False
        self._goal_reached = False
        self._in_blind_zone = False
        self._gx = 0.0
        self._gy = 0.0
        self._debounce_count = 0
        self._last_cam_t = None
        self._last_seen_t = None
        self._marker_id = None
        self._prev_odom = None

    @property
    def last_seen_t(self) -> float | None:
        return self._last_seen_t

    def mark_reached(self) -> None:
        self._goal_active = True
        self._goal_reached = True

    def get_debug_state(self) -> dict[str, Any]:
        active = self._goal_active
        reached = self._goal_reached
        blind = self._in_blind_zone
        gx, gy = self._gx, self._gy
        if active and math.isfinite(gx) and math.isfinite(gy):
            dist = math.hypot(gx, gy)
            yaw_deg = math.degrees(math.atan2(gy, gx))
            return {
                "goal_active": True,
                "goal_reached": reached,
                "in_blind_zone": blind,
                "goal_x_m": round(gx, 4),
                "goal_y_m": round(gy, 4),
                "goal_dist_m": round(dist, 4) if math.isfinite(dist) else None,
                "goal_yaw_deg": round(yaw_deg, 2) if math.isfinite(yaw_deg) else None,
            }
        return {
            "goal_active": False,
            "goal_reached": reached,
            "in_blind_zone": blind,
            "goal_x_m": None,
            "goal_y_m": None,
            "goal_dist_m": None,
            "goal_yaw_deg": None,
        }

    def _compute_planar_delta(
        self, odom_pose: OdomPose | None
    ) -> tuple[float, float, float]:
        if odom_pose is None:
            return (0.0, 0.0, 0.0)
        prev = self._prev_odom
        if prev is None:
            self._prev_odom = odom_pose
            return (0.0, 0.0, 0.0)
        if odom_pose.timestamp <= prev.timestamp:
            return (0.0, 0.0, 0.0)

        dx_world = odom_pose.x - prev.x
        dy_world = odom_pose.y - prev.y
        cos_p = math.cos(prev.yaw)
        sin_p = math.sin(prev.yaw)
        dx = cos_p * dx_world + sin_p * dy_world
        dy = -sin_p * dx_world + cos_p * dy_world
        raw_dyaw = odom_pose.yaw - prev.yaw
        dyaw = math.atan2(math.sin(raw_dyaw), math.cos(raw_dyaw))

        self._prev_odom = odom_pose
        return (dx, dy, dyaw)

    def _process_camera_frame(
        self, goal_observation: GoalObservation | None, t_now: float
    ) -> bool:
        if goal_observation is None or not math.isfinite(t_now):
            return False

        cam_t = goal_observation.timestamp
        if self._last_cam_t is not None and cam_t <= self._last_cam_t:
            return False

        self._last_cam_t = cam_t
        if (
            goal_observation.detected
            and goal_observation.x is not None
            and goal_observation.y is not None
        ):
            if goal_observation.marker_id != self._marker_id:
                self._marker_id = goal_observation.marker_id
                self._debounce_count = 0
            self._debounce_count += 1
            raw_debounce = self._config.entry_debounce_frames
            required_frames = (
                1 if raw_debounce is None or raw_debounce <= 1 else raw_debounce
            )
            if self._debounce_count >= required_frames:
                self._goal_active = True
                self._gx = goal_observation.x
                self._gy = goal_observation.y
                self._last_seen_t = float(cam_t)
                return True
            return False

        if not self._goal_active:
            self._debounce_count = 0
        return False

    def _propagate_goal_with_odometry(self, dx: float, dy: float, dyaw: float) -> None:
        x_p = self._gx - dx
        y_p = self._gy - dy
        cos_d = math.cos(dyaw)
        sin_d = math.sin(dyaw)
        self._gx = x_p * cos_d + y_p * sin_d
        self._gy = -x_p * sin_d + y_p * cos_d

    def _evaluate_arrival_and_timeout(
        self, distance_m: float, fresh: bool, t_now: float, has_odom: bool = True
    ) -> None:
        if not has_odom:
            self._in_blind_zone = False
        elif distance_m <= self._config.cam_blind_trigger_m:
            self._in_blind_zone = True
        elif fresh or distance_m > self._config.cam_blind_trigger_m + 0.05:
            self._in_blind_zone = False

        if distance_m <= self._config.arrival_threshold_m:
            self._goal_reached = True
        elif (
            (not self._in_blind_zone)
            and (self._last_seen_t is not None)
            and ((t_now - self._last_seen_t) > self._config.t_lost_timeout_s)
        ):
            self._goal_active = False
            self._in_blind_zone = False
            self._gx = 0.0
            self._gy = 0.0
            self._debounce_count = 0
            self._last_seen_t = None

    def update(
        self,
        goal_observation: GoalObservation | None,
        odom_pose: OdomPose | None,
        t_now: float,
    ) -> GoalStatus:
        if self._goal_reached:
            return GoalStatus(
                goal_active=True,
                goal_reached=True,
                desired_yaw=0.0,
                distance_m=math.hypot(self._gx, self._gy),
            )

        dx, dy, dyaw = self._compute_planar_delta(odom_pose)
        fresh = self._process_camera_frame(goal_observation, t_now)

        if not self._goal_active:
            return GoalStatus(
                goal_active=False,
                goal_reached=False,
                desired_yaw=0.0,
                distance_m=0.0,
            )

        if not fresh:
            self._propagate_goal_with_odometry(dx, dy, dyaw)

        distance_m = math.hypot(self._gx, self._gy)
        desired_yaw = math.atan2(self._gy, self._gx)
        self._evaluate_arrival_and_timeout(
            distance_m, fresh, t_now, has_odom=(odom_pose is not None)
        )

        return GoalStatus(
            goal_active=self._goal_active,
            goal_reached=self._goal_reached,
            desired_yaw=(
                desired_yaw if self._goal_active and not self._goal_reached else 0.0
            ),
            distance_m=distance_m if self._goal_active else 0.0,
        )
