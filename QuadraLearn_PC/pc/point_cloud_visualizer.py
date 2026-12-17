from __future__ import annotations

import math
import time
from matplotlib.colors import to_rgba
from dataclasses import dataclass
from typing import Any

import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection, PolyCollection
from matplotlib.patches import Circle, Patch, Rectangle
import numpy as np

try:
    from .telemetry_contracts import (
        GoalObservation,
        MotionCommand,
        NavState,
        PointTag,
        TelemetryPacket,
    )
except ImportError:
    from pc.telemetry_contracts import (  # pyright: ignore[reportMissingImports]
        GoalObservation,
        MotionCommand,
        NavState,
        PointTag,
        TelemetryPacket,
    )

__all__ = ["PointCloudVisualizer", "VisualizerConfig"]

ROBOT_COLOR: str = "black"
# Standing dimensions in metres from rpi/config.py and ESP32 robot_geometry.cpp.
CHASSIS_HALF_WIDTH_M = 0.066
CHASSIS_HALF_LENGTH_M = 0.1515
FOOTPRINT_HALF_WIDTH_M = 0.135
FOOT_RADIUS_M = 0.0195
FRONT_EDGE_M = 0.210
GRID_ALPHA: float = 0.3


@dataclass
class VisualizerConfig:
    """Configuration for the 2D robot-centered point-cloud visualizer."""

    max_range_m: float = 0.8
    title: str = "Obstacle Memory"
    point_size: int = 12
    obstacle_color: str = "tab:blue"
    boundary_color: str = "red"
    obstacle_marker: str = "^"
    boundary_marker: str = "o"
    show_hard_stop_box: bool = True
    hard_stop_half_width_m: float = 0.145
    hard_stop_min_x_m: float = 0.1515
    hard_stop_range_m: float = 0.36

    def __post_init__(self) -> None:
        max_range: Any = self.max_range_m
        if (
            isinstance(max_range, bool)
            or not isinstance(max_range, (int, float))
            or not math.isfinite(max_range)
            or max_range <= 0.0
        ):
            raise ValueError(f"max_range_m must be finite and > 0, got {max_range!r}")
        if not isinstance(self.show_hard_stop_box, bool):
            raise TypeError(
                f"show_hard_stop_box must be a bool, got {self.show_hard_stop_box!r}"
            )
        for name, require_pos in (
            ("hard_stop_half_width_m", True),
            ("hard_stop_min_x_m", False),
            ("hard_stop_range_m", True),
        ):
            val: Any = getattr(self, name)
            if (
                isinstance(val, bool)
                or not isinstance(val, (int, float))
                or not math.isfinite(val)
                or (val <= 0.0 if require_pos else val < 0.0)
            ):
                op = "> 0" if require_pos else ">= 0"
                raise ValueError(f"{name} must be finite and {op}, got {val!r}")
        if self.hard_stop_min_x_m >= self.hard_stop_range_m:
            raise ValueError(
                "hard_stop_min_x_m must be < hard_stop_range_m, "
                f"got {self.hard_stop_min_x_m!r}, {self.hard_stop_range_m!r}"
            )


class PointCloudVisualizer:
    """Matplotlib window rendering verified TelemetryPacket snapshots."""

    def __init__(self, config: VisualizerConfig | None = None) -> None:
        self.config = config if config is not None else VisualizerConfig()
        self._closed: bool = False
        self._frame_time = time.monotonic()
        self._stale = False
        self._fig: Any = None
        self._ax: Any = None
        self._robot_artist: Any = None
        self._robot_arrow: Any = None
        self._hard_stop_patch: Any = None
        self._obstacle_artist: Any = None
        self._line_artist: Any = None
        self._boundary_artist: Any = None
        self._goal_artist: Any = None
        self._nav_text: Any = None
        self._goal_text: Any = None
        self._points_text: Any = None

    def start_visualization(self) -> None:
        """Open the Matplotlib figure window (idempotent if already open)."""
        if self.is_open():
            return

        self._closed = False
        plt.ion()
        self._fig, self._ax = plt.subplots(figsize=(8, 8), layout="constrained")
        self._frame_time = time.monotonic()

        self._setup_axes()
        self._draw_robot()
        self._arena = PolyCollection([], edgecolors="#ffffff", linewidths=.6, zorder=.35)
        self._ax.add_collection(self._arena)
        self._outline, = self._ax.plot([], [], color="#ba384c", lw=1.6, zorder=1.1)
        self._arena_visible = False
        self._line_artist = LineCollection([], linewidths=2.2, zorder=3,
                                           colors="#087d85", label="_hidden")
        self._ax.add_collection(self._line_artist)

        self._obstacle_artist = self._ax.scatter(
            [],
            [],
            marker=self.config.obstacle_marker,
            s=self.config.point_size,
            c=self.config.obstacle_color,
            zorder=4,
            label="Obstacle (LiDAR)",
        )
        self._boundary_artist = self._ax.scatter(
            [],
            [],
            marker=self.config.boundary_marker,
            s=self.config.point_size,
            c=self.config.boundary_color,
            zorder=4,
            label="Boundary (tape)",
        )
        self._goal_artist = self._ax.scatter(
            [],
            [],
            marker="*",
            s=120,
            c="tab:green",
            zorder=5,
            label="Goal (marker)",
        )
        self._ax.legend(loc="lower right", fontsize="small", title="Faded points are remembered",
                        title_fontsize="small")

        hud_bbox = {
            "boxstyle": "round,pad=0.3",
            "facecolor": "white",
            "alpha": 0.75,
            "edgecolor": "0.8",
        }
        self._nav_text = self._ax.text(
            0.02,
            0.98,
            "Nav: --",
            transform=self._ax.transAxes,
            va="top",
            ha="left",
            fontsize=8,
            family="monospace",
            bbox=hud_bbox,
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
            bbox=hud_bbox,
        )
        self._points_text = self._ax.text(
            0.98,
            0.98,
            self._format_points_text(0, 0),
            transform=self._ax.transAxes,
            va="top",
            ha="right",
            fontsize=8,
            family="monospace",
            bbox=hud_bbox,
        )

        self._fig.canvas.mpl_connect("close_event", self._on_close)
        self._refresh()

    def update_graph(self, packet: TelemetryPacket | None, *, teleop_text: str = "") -> None:
        """Render a verified TelemetryPacket (or flush GUI events if None)."""
        if not self.is_open():
            return

        if packet is None:
            if time.monotonic() - self._frame_time > 1.5 and not self._stale:
                self._stale = True
                self._ax.set_title("NO NEW TELEMETRY  |  Last map frozen", color="crimson")
                self._refresh()
            self.pump_events()
            return

        self._frame_time = time.monotonic()
        self._stale = False
        self._ax.set_title(self.config.title + ("  |  " + packet.phase if packet.phase else ""), color="black")
        xy = packet.point_cloud.xy
        tags = packet.point_cloud.tags
        obs_xy = xy[tags == PointTag.OBSTACLE]
        bnd_xy = xy[tags == PointTag.BOUNDARY]
        self._obstacle_artist.set_offsets(self._to_screen(obs_xy))
        self._boundary_artist.set_offsets(self._to_screen(bnd_xy))
        ages = packet.point_cloud.timestamp - packet.point_cloud.points[:, 3]
        # Draw exactly the Pi's segments. Never fit, merge or retain previous lines.
        lines = packet.point_cloud.lidar_lines
        label = "LiDAR fit" if lines is not None else "_hidden"
        show = packet.arena is not None
        if self._line_artist.get_label() != label or self._arena_visible != show:
            self._line_artist.set_label(label)
            self._arena_visible = show
            self._legend()
        self._draw_arena(packet.arena)
        if lines:
            indices = np.asarray(lines, dtype=int)
            self._line_artist.set_segments(self._to_screen(xy)[indices])
            self._line_artist.set_alpha(np.where(ages[indices].min(axis=1) <= 0.5, 1.0, 0.45))
        else:
            self._line_artist.set_segments([])
        for tag, artist, color in ((PointTag.OBSTACLE, self._obstacle_artist, self.config.obstacle_color),
                                   (PointTag.BOUNDARY, self._boundary_artist, self.config.boundary_color)):
            age = ages[tags == tag]
            colors = np.tile(to_rgba(color), (len(age), 1))
            colors[:, 3] = np.where(age <= 0.5, 1.0, 0.30)
            artist.set_facecolors(colors)
            artist.set_edgecolors(colors)
        live = packet.goal is not None and packet.goal.detected
        goal = packet.goal if live else packet.remembered_goal
        self._goal_artist.set_alpha(1.0 if live else 0.45)
        self._update_goal_artist(goal)
        nav_text = self._format_nav_text(packet.nav_state, packet.motion_command)
        self._nav_text.set_text(nav_text + ("\n\n" + teleop_text if teleop_text else ""))
        self._goal_text.set_text(
            self._format_goal_text(goal).replace("Goal detected: True", "Last seen") if not live
            else self._format_goal_text(goal)
        )
        self._points_text.set_text(self._format_points_text(len(obs_xy), len(bnd_xy)))
        self._refresh()

    # Each incoming snapshot replaces this layer. No visit memory on the PC.
    _palette = ("#dfe5ef", "#a9e3ce", "#9689b0", "#ffba45")

    def _legend(self):
        handles, labels = self._ax.get_legend_handles_labels()
        if self._arena_visible:
            handles = [Patch(color=color) for color in self._palette] + handles
            labels = ["Unexplored", "Explored (est.)", "LiDAR cell", "Current target"] + labels
        self._ax.legend(handles, labels, loc="lower right", fontsize="small",
                        title="Faded points are remembered", title_fontsize="small")

    def _draw_arena(self, data):
        if data is None:
            self._arena.set_verts([])
            self._outline.set_data([], [])
            if self._hard_stop_patch is not None:
                c = self.config
                w, low = c.hard_stop_half_width_m, c.hard_stop_min_x_m
                self._hard_stop_patch.set_bounds(-w, low, 2*w, c.hard_stop_range_m-low)
            return
        x, y, yaw = data["pose"]
        half = np.array(data["size"])/2
        shape = data["shape"]
        delta = 2*half / shape
        corners = np.array([[0,0],[1,0],[1,1],[0,1]])
        cells = np.indices(shape).reshape(2, -1).T
        vertices = (cells[:, None, :] + corners)*delta-half
        def screen(points):
            dx, dy = points[..., 0]-x, points[..., 1]-y
            c, s = math.cos(yaw), math.sin(yaw)
            return np.stack((s*dx-c*dy, c*dx+s*dy), axis=-1)
        self._arena.set_verts(screen(vertices))
        states = np.frombuffer(data["cells"].encode("ascii"), dtype=np.uint8)-48
        if data["target"] is not None:
            states[data["target"]] = 3
        self._arena.set_facecolors(np.asarray(self._palette)[states])
        self._outline.set_data(*screen((2*corners[[0,1,2,3,0]]-1)*half).T)
        if self._hard_stop_patch is not None:
            w, low, high = data["box"]
            self._hard_stop_patch.set_bounds(-w, low, 2*w, high-low)

    def pump_events(self) -> None:
        """Keep the GUI responsive when no new packet arrived."""
        if not self.is_open():
            return
        try:
            self._fig.canvas.flush_events()
        except (RuntimeError, ValueError):
            self._closed = True

    def is_open(self) -> bool:
        """Return True if started, not closed, and figure still exists."""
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
        self._robot_artist = None
        self._robot_arrow = None
        self._hard_stop_patch = None
        self._obstacle_artist = None
        self._line_artist = None
        self._boundary_artist = None
        self._goal_artist = None
        self._nav_text = None
        self._goal_text = None
        self._points_text = None
        if fig is not None:
            try:
                plt.close(fig)
            except (RuntimeError, ValueError):
                pass

    def _setup_axes(self) -> None:
        r = float(self.config.max_range_m)
        self._ax.set_title(self.config.title)
        self._ax.set_xlim(-r, r)
        self._ax.set_ylim(-r, r)
        self._ax.set_aspect("equal")
        self._ax.grid(True, alpha=GRID_ALPHA)
        self._ax.set_xlabel("Right (+) / Left (-) [m]")
        self._ax.set_ylabel("Forward (+) / Behind (-) [m]")

    def _draw_robot(self) -> None:
        if self.config.show_hard_stop_box:
            r_safe = float(self.config.hard_stop_half_width_m)
            min_x = float(self.config.hard_stop_min_x_m)
            r_hard = float(self.config.hard_stop_range_m)
            self._hard_stop_patch = self._ax.add_patch(
                Rectangle(
                    (-r_safe, min_x),
                    2.0 * r_safe,
                    r_hard - min_x,
                    fill=False,
                    linestyle="--",
                    edgecolor="orange",
                    linewidth=1.0,
                    alpha=0.8,
                    zorder=1.5,
                    label="Hard-stop box",
                )
            )
        # Draw in map coordinates so the footprint scales with the axes.
        w, h = CHASSIS_HALF_WIDTH_M, CHASSIS_HALF_LENGTH_M
        style = dict(facecolor=ROBOT_COLOR, edgecolor="none", zorder=2)
        self._robot_artist = self._ax.add_patch(
            Rectangle((-w, -h), 2*w, 2*h, label="Robot", **style)
        )
        self._ax.add_patch(Rectangle((-0.02, h), 0.04, FRONT_EDGE_M-h, **style))
        foot_x = FOOTPRINT_HALF_WIDTH_M - FOOT_RADIUS_M
        for y in (0.1115, -0.1075):  # Nominal front and rear foot centres.
            self._ax.add_patch(Rectangle((-foot_x, y-0.012), 2*foot_x, 0.024, **style))
            for x in (-foot_x, foot_x):
                self._ax.add_patch(Circle((x, y), FOOT_RADIUS_M, **style))
        self._robot_arrow = self._ax.arrow(
            0.0, 0.0, 0.0, 0.12, width=0.018, head_width=0.073,
            head_length=0.05, length_includes_head=True, color="white", lw=0, zorder=3,
        )

    @staticmethod
    def _to_screen(xy: np.ndarray) -> np.ndarray:
        """Map (N, 2) body-frame [x, y] to screen [horizontal, vertical] = [-y, x]."""
        if len(xy) == 0:
            return np.empty((0, 2), dtype=np.float64)
        return np.column_stack((-xy[:, 1], xy[:, 0]))

    def _update_goal_artist(self, goal: GoalObservation | None) -> None:
        if (
            goal is not None
            and goal.detected
            and goal.x is not None
            and goal.y is not None
        ):
            goal_xy = np.array([[goal.x, goal.y]], dtype=np.float64)
            self._goal_artist.set_offsets(self._to_screen(goal_xy))
            return
        self._goal_artist.set_offsets(np.empty((0, 2), dtype=np.float64))

    @staticmethod
    def _format_nav_text(
        nav_state: NavState | None, command: MotionCommand | None
    ) -> str:
        if nav_state is None and command is None:
            return "Nav: --"
        lines = [f"State: {nav_state.value}" if nav_state is not None else "State: --"]
        if command is not None:
            lines.extend(
                (
                    f"Cmd: fwd: {command.forward_m_s:.3f} m/s",
                    f"turn: {command.turn_rad_s:+.3f} rad/s "
                    f"({math.degrees(command.turn_rad_s):+.1f} deg/s)",
                )
            )
        else:
            lines.append("Cmd: --")
        return "\n".join(lines)

    @staticmethod
    def _format_goal_text(goal: GoalObservation | None) -> str:
        if goal is None:
            return "Goal: None"
        header = (
            f"Goal detected: {goal.detected} (id={goal.marker_id})"
            if goal.marker_id is not None
            else f"Goal detected: {goal.detected}"
        )
        gx = goal.x if goal.x is not None else 0.0
        gy = goal.y if goal.y is not None else 0.0
        gyaw = math.atan2(gy, gx) if goal.detected else 0.0
        return "\n".join(
            (
                header,
                f"x: {gx:+.3f} m, y: {gy:+.3f} m",
                f"yaw: {gyaw:+.3f} rad ({math.degrees(gyaw):+.1f} deg)",
                f"t: {goal.timestamp:.2f} s",
            )
        )

    @staticmethod
    def _format_points_text(obstacle_count: int, boundary_count: int) -> str:
        return f"Obs: {obstacle_count}\nBnd: {boundary_count}"

    def _refresh(self) -> None:
        try:
            self._fig.canvas.draw_idle()
            self._fig.canvas.flush_events()
        except (RuntimeError, ValueError):
            self._closed = True

    def _on_close(self, _event: object) -> None:
        self._closed = True
