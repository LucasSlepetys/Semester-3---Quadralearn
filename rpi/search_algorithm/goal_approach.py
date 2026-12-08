from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, TypeGuard

try:
    from ..contracts import GoalObservation, OdomPose
except ImportError:
    from contracts import (  # pyright: ignore[reportMissingImports]
        GoalObservation,
        OdomPose,
    )

__all__ = ["GoalApproach", "GoalStatus"]


def _wrap_to_pi(angle: float) -> float:
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped <= -math.pi else wrapped


def _is_finite_number(value: Any) -> TypeGuard[int | float]:
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
    )


@dataclass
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
        self._prev_planar_pose: tuple[float, float, float, float] | None = None

    def reset(self) -> None:
        self._goal_active = False
        self._goal_reached = False
        self._in_blind_zone = False
        self._gx = 0.0
        self._gy = 0.0
        self._debounce_count = 0
        self._last_cam_t = None
        self._last_seen_t = None
        self._prev_planar_pose = None

    def _compute_planar_delta(
        self, odom_pose: OdomPose | None
    ) -> tuple[float, float, float]:
        if odom_pose is None:
            return (0.0, 0.0, 0.0)
        raw_vals = (odom_pose.x, odom_pose.y, odom_pose.yaw, odom_pose.timestamp)
        if not all(_is_finite_number(v) for v in raw_vals):
            return (0.0, 0.0, 0.0)
        cx, cy, cyaw, ct = (
            float(odom_pose.x),
            float(odom_pose.y),
            float(odom_pose.yaw),
            float(odom_pose.timestamp),
        )
        if self._prev_planar_pose is None:
            self._prev_planar_pose = (cx, cy, cyaw, ct)
            return (0.0, 0.0, 0.0)
        if ct <= self._prev_planar_pose[3]:
            return (0.0, 0.0, 0.0)

        px, py, pyaw, _ = self._prev_planar_pose
        dx_world = cx - px
        dy_world = cy - py
        cos_p = math.cos(pyaw)
        sin_p = math.sin(pyaw)
        dx = cos_p * dx_world + sin_p * dy_world
        dy = -sin_p * dx_world + cos_p * dy_world
        dyaw = _wrap_to_pi(cyaw - pyaw)

        self._prev_planar_pose = (cx, cy, cyaw, ct)
        return (dx, dy, dyaw)

    def _process_camera_frame(
        self, goal_observation: GoalObservation | None, t_now: float
    ) -> bool:
        if goal_observation is None or not _is_finite_number(t_now):
            return False

        raw_t = goal_observation.timestamp
        if not _is_finite_number(raw_t):
            return False

        cam_t = float(raw_t)
        if self._last_cam_t is not None and cam_t <= self._last_cam_t:
            return False

        self._last_cam_t = cam_t
        if bool(goal_observation.detected):
            raw_x = goal_observation.x
            raw_y = goal_observation.y
            if not (_is_finite_number(raw_x) and _is_finite_number(raw_y)):
                return False

            self._debounce_count += 1
            raw_debounce = self._config.entry_debounce_frames
            required_frames = (
                1 if raw_debounce is None or raw_debounce <= 1 else raw_debounce
            )
            if self._debounce_count >= required_frames:
                self._goal_active = True
                self._gx = float(raw_x)
                self._gy = float(raw_y)
                self._last_seen_t = float(t_now)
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
        self, distance_m: float, fresh: bool, t_now: float
    ) -> None:
        if distance_m <= self._config.cam_blind_trigger_m:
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
        self._evaluate_arrival_and_timeout(distance_m, fresh, t_now)

        return GoalStatus(
            goal_active=self._goal_active,
            goal_reached=self._goal_reached,
            desired_yaw=(
                desired_yaw if self._goal_active and not self._goal_reached else 0.0
            ),
            distance_m=distance_m if self._goal_active else 0.0,
        )

    def get_debug_state(self) -> dict[str, Any]:
        return {
            "goal_active": self._goal_active,
            "goal_reached": self._goal_reached,
            "in_blind_zone": self._in_blind_zone,
            "gx": self._gx,
            "gy": self._gy,
            "debounce_count": self._debounce_count,
            "last_cam_t": self._last_cam_t,
            "last_seen_t": self._last_seen_t,
        }
