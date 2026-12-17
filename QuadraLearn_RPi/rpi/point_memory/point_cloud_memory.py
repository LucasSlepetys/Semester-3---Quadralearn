from __future__ import annotations

import math
from dataclasses import replace
from dataclasses import dataclass

import numpy as np

try:
    from ..contracts import GoalObservation, OdomPose, PointCloud, PointTag
except ImportError:
    from rpi.contracts import (  # pyright: ignore[reportMissingImports]
        GoalObservation,
        OdomPose,
        PointCloud,
        PointTag,
    )

__all__ = [
    "ObstacleMemory",
    "ObstacleMemoryConfig",
]


# ============================================================================
# Configuration
# ============================================================================


@dataclass
class ObstacleMemoryConfig:
    """Tuning parameters for ObstacleMemory."""

    t_decay_s: float = 4.5  # Max age of a stored point [s]
    memory_max_range_m: float = 0.8  # Max distance for accepting and keeping points [m]
    r_merge_m: float = 0.01  # Merge radius for duplicate suppression [m]
    max_obstacle_points: int = 300  # Hard cap of the obstacle (LiDAR) buffer
    max_boundary_points: int = 300  # Hard cap of the boundary (camera) buffer
    odometry_shifting: bool = True
    lidar_sweep_s: float = 4.5  # Max LiDAR age when odometry_shifting is False [s]

    def __post_init__(self) -> None:
        if not isinstance(self.odometry_shifting, bool):
            raise TypeError(
                f"odometry_shifting must be a bool, got {self.odometry_shifting!r}"
            )
        sweep = self.lidar_sweep_s
        if (
            isinstance(sweep, (bool, np.bool_))
            or not isinstance(sweep, (int, float, np.integer, np.floating))
            or not math.isfinite(float(sweep))
            or float(sweep) <= 0.0
        ):
            raise ValueError(f"lidar_sweep_s must be finite and > 0, got {sweep!r}")
        self.lidar_sweep_s = float(sweep)


# ============================================================================
# Obstacle Memory
# ============================================================================


class ObstacleMemory:
    """Rolling body-frame spatial memory for LiDAR obstacles and camera boundaries."""

    def __init__(self, config: ObstacleMemoryConfig | None = None) -> None:
        self.config = config if config is not None else ObstacleMemoryConfig()
        self.reset()

    def reset(self) -> None:
        """Empty both buffers and forget the saved odometry pose and camera timestamp."""
        self._obs_xy = np.empty((0, 2), dtype=np.float64)
        self._obs_t = np.empty(0, dtype=np.float64)
        self._bnd_xy = np.empty((0, 2), dtype=np.float64)
        self._bnd_t = np.empty(0, dtype=np.float64)
        self._prev_odom: OdomPose | None = None
        self.remembered_goal: GoalObservation | None = None
        self._last_camera_t: float | None = None
        self._snapshot = PointCloud.empty(0.0)
        self._phase2_lidar = None
        self._lines = None

    def update(
        self,
        t_now: float,
        odom_pose: OdomPose | None = None,
        lidar_points: PointCloud | None = None,
        camera_points: PointCloud | None = None,
        goal: GoalObservation | None = None,
        *,
        phase2: bool = False,
        luna_pan: tuple[float, float, bool] | None = None,
    ) -> PointCloud:
        """Run one memory update and return the new PointCloud snapshot.

        t_now:         current monotonic time [s].
        odom_pose:     latest cumulative odometry pose, or None if unavailable.
        lidar_points:  LiDAR hits received since the last tick, or None.
        camera_points: boundary points from the latest camera frame (or
                       PointCloud.empty(ts) for an empty frame), or None;
                       processed only when its timestamp advances past the last
                       camera frame. Merged into the boundary buffer when
                       odometry_shifting is True, otherwise it replaces it.
        """
        t_now = float(t_now)

        if phase2 and self._phase2_lidar is None:
            from .phase2_lidar import Phase2Lidar
            self._phase2_lidar = Phase2Lidar(self.config)
        elif not phase2 and self._phase2_lidar is not None:
            self._phase2_lidar = None
            self._lines = None
            self._obs_xy = np.empty((0, 2), dtype=np.float64)
            self._obs_t = np.empty(0, dtype=np.float64)

        if self.config.odometry_shifting:
            self._apply_odometry(odom_pose)
        if goal is not None and goal.detected and (
            self.remembered_goal is None or goal.timestamp > self.remembered_goal.timestamp
        ):
            self.remembered_goal = goal
        ttl = self.config.t_decay_s if self.config.odometry_shifting else 0.6
        if self._phase2_lidar is not None:
            ttl = self._phase2_lidar.p.goal_memory_s
        if self.remembered_goal and t_now - self.remembered_goal.timestamp > ttl:
            self.remembered_goal = None
        self._expire_points(t_now)

        if self._phase2_lidar is not None:
            # Replace the entire obstacle layer so retracted evidence disappears
            # on this tick. Never feed projected points through the raw cache.
            self._obs_xy, self._obs_t, self._lines = self._phase2_lidar.update(
                t_now, lidar_points, luna_pan
            )
        elif lidar_points is not None and len(lidar_points) > 0:
            self._obs_xy, self._obs_t = self._ingest(
                self._obs_xy,
                self._obs_t,
                lidar_points.xy,
                lidar_points.timestamps,
            )

        if camera_points is not None and (
            self._last_camera_t is None or camera_points.timestamp > self._last_camera_t
        ):
            self._last_camera_t = float(camera_points.timestamp)
            if not self.config.odometry_shifting:
                keep = self._in_range(camera_points.xy)
                self._bnd_xy = camera_points.xy[keep]
                self._bnd_t = camera_points.timestamps[keep]
            elif len(camera_points) > 0:
                self._bnd_xy, self._bnd_t = self._ingest(
                    self._bnd_xy,
                    self._bnd_t,
                    camera_points.xy,
                    camera_points.timestamps,
                )

        self._obs_xy, self._obs_t = self._cap_oldest_first(
            self._obs_xy, self._obs_t, self.config.max_obstacle_points
        )
        self._bnd_xy, self._bnd_t = self._cap_oldest_first(
            self._bnd_xy, self._bnd_t, self.config.max_boundary_points
        )

        self._snapshot = self._build_snapshot(t_now)
        return self._snapshot

    def get_active_points(self) -> PointCloud:
        """Return the latest immutable PointCloud snapshot (empty before first update)."""
        return self._snapshot

    def _apply_odometry(self, odom_pose: OdomPose | None) -> None:
        """Shift and rotate all stored points opposite to the motion since the saved pose.

        Skipped when no pose is given, on the first pose after startup/reset
        (it is only saved), or when the pose timestamp has not advanced.
        """
        if odom_pose is None:
            return
        prev_pose = self._prev_odom
        if prev_pose is not None and odom_pose.timestamp <= prev_pose.timestamp:
            return

        self._prev_odom = odom_pose
        if prev_pose is None:
            return

        dx, dy, dtheta = self._compute_planar_delta(prev_pose, odom_pose)
        if self._phase2_lidar is not None:
            scale = self._phase2_lidar.p.odom_scale
            dx, dy = dx * scale, dy * scale
        g = self.remembered_goal
        if g is not None and g.x is not None and g.y is not None:
            xy = self._transform_points_inverse(np.array([[g.x, g.y]]), dx, dy, dtheta)
            self.remembered_goal = replace(g, x=float(xy[0, 0]), y=float(xy[0, 1]))
        if self._phase2_lidar is not None:
            self._phase2_lidar.shift(dx, dy, dtheta)
        else:
            self._obs_xy = self._transform_points_inverse(self._obs_xy, dx, dy, dtheta)
        self._bnd_xy = self._transform_points_inverse(self._bnd_xy, dx, dy, dtheta)

    @staticmethod
    def _compute_planar_delta(
        prev_pose: OdomPose, curr_pose: OdomPose
    ) -> tuple[float, float, float]:
        """Convert two cumulative poses into the robot's own motion step.

        Returns (dx, dy, dtheta): forward [m], left [m] and CCW turn [rad, wrapped
        to (-pi, pi]] expressed in the body frame of ``prev_pose``.
        """
        dx_world = curr_pose.x - prev_pose.x
        dy_world = curr_pose.y - prev_pose.y
        cos_yaw = math.cos(prev_pose.yaw)
        sin_yaw = math.sin(prev_pose.yaw)

        dx = cos_yaw * dx_world + sin_yaw * dy_world
        dy = -sin_yaw * dx_world + cos_yaw * dy_world

        dyaw = curr_pose.yaw - prev_pose.yaw
        dtheta = math.atan2(math.sin(dyaw), math.cos(dyaw))
        return dx, dy, dtheta

    @staticmethod
    def _transform_points_inverse(
        xy: np.ndarray, dx: float, dy: float, dtheta: float
    ) -> np.ndarray:
        """Move stored body-frame points opposite to a robot motion step.

        xy: (N, 2) points [m] in the old body frame. Shifts by (-dx, -dy), then
        rotates by R(-dtheta). Returns a new (N, 2) array in the new body frame.
        """
        x_shifted = xy[:, 0] - dx
        y_shifted = xy[:, 1] - dy
        cos_t = math.cos(dtheta)
        sin_t = math.sin(dtheta)
        x_new = cos_t * x_shifted + sin_t * y_shifted
        y_new = -sin_t * x_shifted + cos_t * y_shifted
        return np.column_stack((x_new, y_new))

    def _expire_points(self, t_now: float) -> None:
        """Drop stored points that are too old or beyond memory_max_range_m.

        In Phase 1 with odometry both buffers expire after t_decay_s. Without it,
        obstacles age out after lidar_sweep_s and boundaries are left untouched
        (they are only replaced by the next camera frame).
        """
        cfg = self.config
        if self._phase2_lidar is None:
            obs_max_age = cfg.t_decay_s if cfg.odometry_shifting else cfg.lidar_sweep_s
            obs_keep = ((t_now - self._obs_t) <= obs_max_age) & self._in_range(self._obs_xy)
            self._obs_xy, self._obs_t = self._obs_xy[obs_keep], self._obs_t[obs_keep]

        if cfg.odometry_shifting:
            # Phase 2 keeps the rectangle for the whole run. Old camera dots
            # drift with the feet and must not paint duplicate walls on screen.
            tape_age = 2.0 if self._phase2_lidar is not None else cfg.t_decay_s
            bnd_keep = ((t_now - self._bnd_t) <= tape_age) & self._in_range(
                self._bnd_xy
            )
            self._bnd_xy, self._bnd_t = self._bnd_xy[bnd_keep], self._bnd_t[bnd_keep]

    def _in_range(self, xy: np.ndarray) -> np.ndarray:
        """Boolean mask of (N, 2) points within memory_max_range_m."""
        return np.sum(xy**2, axis=1) <= self.config.memory_max_range_m**2

    def _ingest(
        self,
        buf_xy: np.ndarray,
        buf_t: np.ndarray,
        new_xy: np.ndarray,
        new_t: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Adds the incoming points to the list with existing ones.

        Incoming points beyond memory_max_range_m are discarded.
        Each surviving point is compared (squared distance) against the existing
        points and the points already accepted from the same batch. If the
        closest one is within r_merge_m its, (x, y) and t are overwritten with
        the newer hit; otherwise the point is appended.
        """
        if len(new_t) == 0:
            return buf_xy, buf_t

        in_range = self._in_range(new_xy)
        new_xy, new_t = new_xy[in_range], new_t[in_range]

        n_old = len(buf_t)
        n_new = len(new_t)
        if n_new == 0:
            return buf_xy, buf_t

        xy = np.empty((n_old + n_new, 2), dtype=np.float64)
        t = np.empty(n_old + n_new, dtype=np.float64)
        xy[:n_old] = buf_xy
        t[:n_old] = buf_t
        count = n_old
        merge_r2 = self.config.r_merge_m**2

        for point, point_t in zip(new_xy, new_t):
            if count > 0:
                d2 = np.sum((xy[:count] - point) ** 2, axis=1)
                closest = int(np.argmin(d2))
                if d2[closest] <= merge_r2:
                    xy[closest] = point
                    t[closest] = point_t
                    continue
            xy[count] = point
            t[count] = point_t
            count += 1

        return xy[:count], t[:count]

    @staticmethod
    def _cap_oldest_first(
        xy: np.ndarray, t: np.ndarray, cap: int
    ) -> tuple[np.ndarray, np.ndarray]:
        """Keep the ``cap`` newest points by timestamp (array order is not assumed sorted)."""
        n = len(t)
        if n <= cap:
            return xy, t
        newest = np.argsort(t, kind="stable")[n - cap :]
        keep = np.sort(newest)  # preserve the original storage order
        return xy[keep], t[keep]

    def _build_snapshot(self, timestamp: float) -> PointCloud:
        """Combine both buffers into a read-only PointCloud (obstacles first, then boundaries)."""
        n_obs = len(self._obs_t)
        n_bnd = len(self._bnd_t)
        total = n_obs + n_bnd
        if total == 0 and self._lines is None:
            return PointCloud.empty(timestamp)

        pts = np.empty((total, 4), dtype=np.float64)
        if n_obs > 0:
            pts[:n_obs, :2] = self._obs_xy
            pts[:n_obs, 2] = float(PointTag.OBSTACLE)
            pts[:n_obs, 3] = self._obs_t
        if n_bnd > 0:
            pts[n_obs:, :2] = self._bnd_xy
            pts[n_obs:, 2] = float(PointTag.BOUNDARY)
            pts[n_obs:, 3] = self._bnd_t

        return PointCloud(points=pts, timestamp=timestamp, lidar_lines=self._lines)
