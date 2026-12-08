from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

import matplotlib.pyplot as plt
import numpy as np

# ============================================================================
# Constants & Point Tags
# ============================================================================

TAG_OBSTACLE: int = 0
TAG_BOUNDARY: int = 1

ROBOT_COLOR: str = "black"
ROBOT_MARKER_SIZE: int = 8
ARROW_LENGTH_M: float = 0.12
GRID_ALPHA: float = 0.3


# ============================================================================
# Configuration
# ============================================================================


@dataclass
class VisualizerConfig:
    """Configuration for the 2D robot-centered point cloud visualizer."""

    max_range_m: float = 0.8
    title: str = "Obstacle Memory"
    point_size: int = 12
    obstacle_color: str = "tab:blue"
    boundary_color: str = "red"


# ============================================================================
# Point Cloud Visualizer
# ============================================================================


class PointCloudVisualizer:
    """Matplotlib window showing the latest obstacle/boundary point cloud around the robot."""

    def __init__(self, config: VisualizerConfig | None = None) -> None:
        self.config = config if config is not None else VisualizerConfig()
        self._validate_config()
        self._closed: bool = False
        self._fig: Any = None
        self._ax: Any = None
        self._obstacle_artist: Any = None
        self._boundary_artist: Any = None
        self._goal_artist: Any = None
        self._nav_text: Any = None
        self._goal_text: Any = None

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def start_visualization(self) -> None:
        """Open the Matplotlib figure window (idempotent if already open)."""
        self._validate_config()
        if self.is_open():
            return

        self._closed = False
        plt.ion()
        self._fig, self._ax = plt.subplots()

        self._setup_axes(float(self.config.max_range_m), self.config.title)
        self._draw_robot()

        self._obstacle_artist = self._ax.scatter(
            [],
            [],
            s=self.config.point_size,
            c=self.config.obstacle_color,
            label="Obstacle (LiDAR)",
        )
        self._boundary_artist = self._ax.scatter(
            [],
            [],
            s=self.config.point_size,
            c=self.config.boundary_color,
            label="Boundary (tape)",
        )
        self._goal_artist = self._ax.scatter(
            [],
            [],
            marker="*",
            s=120,
            c="tab:green",
            label="Goal (ArUco)",
        )
        self._ax.legend(loc="lower right", fontsize="small")

        self._nav_text = self._ax.text(
            0.02,
            0.98,
            "Nav: --",
            transform=self._ax.transAxes,
            va="top",
            ha="left",
            fontsize=8,
            family="monospace",
            bbox={
                "boxstyle": "round,pad=0.3",
                "facecolor": "white",
                "alpha": 0.75,
                "edgecolor": "0.8",
            },
        )
        self._goal_text = self._ax.text(
            0.02,
            0.02,
            "Goal: None",
            transform=self._ax.transAxes,
            va="bottom",
            ha="left",
            fontsize=8,
            family="monospace",
            bbox={
                "boxstyle": "round,pad=0.3",
                "facecolor": "white",
                "alpha": 0.75,
                "edgecolor": "0.8",
            },
        )

        self._fig.canvas.mpl_connect("close_event", self._on_close)
        self._refresh()

    def update_graph(
        self, point_cloud: Any, goal: Any = None, nav: Any = None
    ) -> None:
        """Update scatter artists from a snapshot, PointCloud, or UDP dict (no-op if closed)."""
        if not self.is_open():
            return

        if point_cloud is None:
            self.pump_events()
            return

        if isinstance(point_cloud, Mapping):
            raw_xy = point_cloud["xy"]
            raw_tags = point_cloud["tags"]
            if goal is None:
                goal = point_cloud.get("goal")
            if nav is None:
                nav = point_cloud.get("nav")
        else:
            raw_xy = point_cloud.xy
            raw_tags = point_cloud.tags
            if goal is None:
                goal = getattr(point_cloud, "goal", None)
            if nav is None:
                nav = getattr(point_cloud, "nav", None)

        xy = self._normalize_xy(raw_xy)
        tags = self._normalize_tags(raw_tags)

        if xy.shape[0] != tags.shape[0]:
            raise ValueError(
                f"xy length ({xy.shape[0]}) does not match tags length ({tags.shape[0]})"
            )

        obstacles = xy[tags == TAG_OBSTACLE]
        boundaries = xy[tags == TAG_BOUNDARY]

        self._obstacle_artist.set_offsets(self._to_screen(obstacles))
        self._boundary_artist.set_offsets(self._to_screen(boundaries))
        self._update_goal_artist(goal)
        self._nav_text.set_text(self._format_nav_text(nav))
        self._goal_text.set_text(self._format_goal_text(goal))
        self._refresh()

    def pump_events(self) -> None:
        """Keep the GUI responsive when no new point cloud packet arrived."""
        if not self.is_open():
            return
        try:
            self._fig.canvas.flush_events()
        except (RuntimeError, ValueError):
            self._closed = True

    def is_open(self) -> bool:
        """Return True iff started, not closed, and figure still exists."""
        return (
            not self._closed
            and self._fig is not None
            and bool(plt.fignum_exists(self._fig.number))
        )

    def close_visualizer(self) -> None:
        """Close the figure window cleanly (idempotent)."""
        self._closed = True
        fig = self._fig
        self._fig = None
        self._ax = None
        self._obstacle_artist = None
        self._boundary_artist = None
        self._goal_artist = None
        self._nav_text = None
        self._goal_text = None
        if fig is not None:
            try:
                plt.close(fig)
            except (RuntimeError, ValueError):
                pass

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _validate_config(self) -> None:
        max_range = self.config.max_range_m
        if (
            isinstance(max_range, bool)
            or not isinstance(max_range, (int, float))
            or not math.isfinite(float(max_range))
            or float(max_range) <= 0.0
        ):
            raise ValueError(f"max_range_m must be finite and > 0, got {max_range!r}")

    def _setup_axes(self, max_range_m: float, title: str) -> None:
        self._ax.set_title(title)
        self._ax.set_xlim(-max_range_m, max_range_m)
        self._ax.set_ylim(-max_range_m, max_range_m)
        self._ax.set_aspect("equal")
        self._ax.grid(True, alpha=GRID_ALPHA)
        self._ax.set_xlabel("Right (+) / Left (-) [m]")
        self._ax.set_ylabel("Forward (+) / Behind (-) [m]")

    def _draw_robot(self) -> None:
        self._ax.plot(
            0.0,
            0.0,
            marker="s",
            markersize=ROBOT_MARKER_SIZE,
            color=ROBOT_COLOR,
            linestyle="none",
            label="Robot",
        )
        self._ax.annotate(
            "",
            xy=(0.0, ARROW_LENGTH_M),
            xytext=(0.0, 0.0),
            arrowprops={"arrowstyle": "-|>", "color": ROBOT_COLOR, "linewidth": 2},
        )

    @staticmethod
    def _normalize_xy(raw_xy: Any) -> np.ndarray:
        if raw_xy is None:
            return np.empty((0, 2), dtype=np.float64)
        arr = np.asarray(raw_xy, dtype=np.float64)
        if arr.size == 0:
            return np.empty((0, 2), dtype=np.float64)
        if arr.ndim != 2 or arr.shape[1] != 2:
            raise ValueError(f"expected xy with shape (N, 2), got {arr.shape}")
        return arr

    @staticmethod
    def _normalize_tags(raw_tags: Any) -> np.ndarray:
        if raw_tags is None:
            return np.empty((0,), dtype=np.int8)
        return np.asarray(raw_tags, dtype=np.int8).reshape(-1)

    @staticmethod
    def _to_screen(xy: np.ndarray) -> np.ndarray:
        """Map (N, 2) body-frame [x, y] to screen [horizontal, vertical] = [-y, x]."""
        if len(xy) == 0:
            return np.empty((0, 2), dtype=np.float64)
        return np.column_stack((-xy[:, 1], xy[:, 0]))

    @staticmethod
    def _is_finite_number(value: Any) -> bool:
        return (
            not isinstance(value, (bool, np.bool_))
            and isinstance(value, (int, float, np.integer, np.floating))
            and math.isfinite(float(value))
        )

    @classmethod
    def _finite_float(cls, value: Any, default: float = 0.0) -> float:
        return float(value) if cls._is_finite_number(value) else default

    @staticmethod
    def _extract_goal_fields(
        goal: Any,
    ) -> tuple[bool, Any, Any, Any, Any, int | None] | None:
        if isinstance(goal, Mapping):
            raw_detected = goal.get("detected", False)
            raw_x = goal.get("x")
            raw_y = goal.get("y")
            raw_yaw = goal.get("yaw")
            raw_ts = goal.get("timestamp")
            raw_marker_id = goal.get("marker_id")
        elif goal is not None and hasattr(goal, "detected"):
            raw_detected = getattr(goal, "detected", False)
            raw_x = getattr(goal, "x", None)
            raw_y = getattr(goal, "y", None)
            raw_yaw = getattr(goal, "yaw", None)
            raw_ts = getattr(goal, "timestamp", None)
            raw_marker_id = getattr(goal, "marker_id", None)
        else:
            return None

        marker_id: int | None = None
        if (
            raw_marker_id is not None
            and not isinstance(raw_marker_id, (bool, np.bool_))
            and isinstance(raw_marker_id, (int, np.integer))
        ):
            marker_id = int(raw_marker_id)

        return (bool(raw_detected), raw_x, raw_y, raw_yaw, raw_ts, marker_id)

    def _update_goal_artist(self, goal: Any) -> None:
        fields = self._extract_goal_fields(goal)
        if fields is not None:
            detected, raw_x, raw_y, _, _, _ = fields
            if (
                detected
                and self._is_finite_number(raw_x)
                and self._is_finite_number(raw_y)
            ):
                goal_xy = np.array([[float(raw_x), float(raw_y)]], dtype=np.float64)
                self._goal_artist.set_offsets(self._to_screen(goal_xy))
                return
        self._goal_artist.set_offsets(np.empty((0, 2), dtype=np.float64))

    @classmethod
    def _format_nav_text(cls, nav: Any) -> str:
        if not isinstance(nav, Mapping):
            return "Nav: --"
        raw_state = nav.get("state")
        state = (
            raw_state
            if isinstance(raw_state, str)
            else ("UNKNOWN" if raw_state is None else str(raw_state))
        )
        raw_phase = nav.get("motion_phase")
        motion_phase = (
            raw_phase
            if isinstance(raw_phase, str)
            else ("UNKNOWN" if raw_phase is None else str(raw_phase))
        )
        rem = cls._finite_float(nav.get("scan_time_remaining_s"))
        fwd = cls._finite_float(nav.get("forward_m_s"))
        turn = cls._finite_float(nav.get("turn_rad_s"))
        phase_line = (
            f"Phase: SCANNING ({rem:.2f} s)"
            if motion_phase == "SCANNING"
            else f"Phase: {motion_phase}"
        )
        return "\n".join(
            (
                f"State: {state}",
                phase_line,
                f"Cmd: fwd: {fwd:.3f} m/s",
                f"turn: {turn:+.3f} rad/s ({math.degrees(turn):+.1f} deg/s)",
            )
        )

    @classmethod
    def _format_goal_text(cls, goal: Any) -> str:
        fields = cls._extract_goal_fields(goal)
        if fields is None:
            return "Goal: None"
        detected, raw_x, raw_y, raw_yaw, raw_ts, marker_id = fields
        gx = cls._finite_float(raw_x)
        gy = cls._finite_float(raw_y)
        if not detected:
            gyaw = 0.0
        elif raw_yaw is not None and cls._is_finite_number(raw_yaw):
            gyaw = float(raw_yaw)
        elif cls._is_finite_number(raw_x) and cls._is_finite_number(raw_y):
            gyaw = math.atan2(float(raw_y), float(raw_x))
        else:
            gyaw = 0.0
        gt = cls._finite_float(raw_ts)
        header = (
            f"Goal detected: {detected} (id={marker_id})"
            if marker_id is not None
            else f"Goal detected: {detected}"
        )
        return "\n".join(
            (
                header,
                f"x: {gx:+.3f} m, y: {gy:+.3f} m",
                f"yaw: {gyaw:+.3f} rad ({math.degrees(gyaw):+.1f} deg)",
                f"t: {gt:.2f} s",
            )
        )

    def _refresh(self) -> None:
        try:
            self._fig.canvas.draw_idle()
            self._fig.canvas.flush_events()
        except (RuntimeError, ValueError):
            self._closed = True

    def _on_close(self, _event: object) -> None:
        self._closed = True
