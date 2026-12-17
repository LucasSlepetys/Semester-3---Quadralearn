from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum, IntEnum
from typing import Any

import numpy as np

__all__ = [
    "GoalObservation",
    "ImuReading",
    "MotionCommand",
    "NavState",
    "OdomPose",
    "PointCloud",
    "PointTag",
    "SystemEvent",
    "SystemState",
    "SystemStatus",
    "TaskAction",
    "TaskRequest",
    "TelemetryPacket",
]


def _to_finite_float(value: Any, field_name: str) -> float:
    """Convert any non-bool real scalar (including NumPy scalars) to a finite Python float."""
    if isinstance(value, (bool, np.bool_)):
        raise TypeError(f"{field_name} must be a finite float, got bool {value!r}")
    try:
        num = float(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{field_name} must be a finite float, got {value!r}") from exc
    if not math.isfinite(num):
        raise ValueError(f"{field_name} must be finite, got {value!r}")
    return num


def _to_marker_id(value: Any) -> int | None:
    """Convert a non-bool non-negative integer (including NumPy ints) to Python int."""
    if value is None:
        return None
    if isinstance(value, (bool, np.bool_)) or not isinstance(value, (int, np.integer)):
        raise TypeError(f"marker_id must be an int or None, got {value!r}")
    marker_id = int(value)
    if marker_id < 0:
        raise ValueError(f"marker_id must be >= 0, got {marker_id!r}")
    return marker_id


class PointTag(IntEnum):
    """Semantic classification for 2D floor points in the body-center frame."""

    OBSTACLE = 0  # Physical obstacle hit from LiDAR
    BOUNDARY = 1  # Red floor-tape hit from Camera


_VALID_TAG_VALUES = tuple(float(tag) for tag in PointTag)


@dataclass(frozen=True, eq=False)
class PointCloud:
    """Immutable body-relative 2D floor points: (N, 4) float64 [x, y, tag, t].

    Coordinate frame: +X forward [m], +Y left [m], tag in PointTag, t [s] on
    the RPi monotonic clock.``timestamp`` is the frame capture time (from a
    sensor) or snapshot update time (from ObstacleMemory).
    """

    points: np.ndarray
    timestamp: float = 0.0
    # Optional pairs of obstacle row indices into this snapshot, never a separate map.
    lidar_lines: tuple[tuple[int, int], ...] | None = None

    def __post_init__(self) -> None:
        ts = _to_finite_float(self.timestamp, "timestamp")
        arr = np.asarray(self.points, dtype=np.float64)

        if arr.size == 0:
            if arr.ndim == 2 and arr.shape[1] != 4:
                raise ValueError(f"points must have shape (N, 4), got {arr.shape}")
            clean = np.empty((0, 4), dtype=np.float64)
        else:
            if arr.ndim != 2 or arr.shape[1] != 4:
                raise ValueError(f"points must have shape (N, 4), got {arr.shape}")
            if not np.isfinite(arr).all():
                raise ValueError("points must contain only finite values")
            if not np.isin(arr[:, 2], _VALID_TAG_VALUES).all():
                raise ValueError(
                    f"points[:, 2] tags must be in {[int(t) for t in PointTag]}"
                )
            clean = np.array(arr, dtype=np.float64, order="C", copy=True)

        clean.flags.writeable = False
        object.__setattr__(self, "points", clean)
        object.__setattr__(self, "timestamp", ts)

    @property
    def xy(self) -> np.ndarray:
        """Read-only (N, 2) view of [x, y] floor coordinates [m]."""
        return self.points[:, :2]

    @property
    def tags(self) -> np.ndarray:
        """Read-only (N,) view of numeric PointTag values."""
        return self.points[:, 2]

    @property
    def timestamps(self) -> np.ndarray:
        """Read-only (N,) view of per-point measurement timestamps [s]."""
        return self.points[:, 3]

    def __len__(self) -> int:
        return int(self.points.shape[0])

    @classmethod
    def empty(cls, timestamp: float = 0.0) -> PointCloud:
        """Return an empty PointCloud stamped with ``timestamp``."""
        return cls(points=np.empty((0, 4), dtype=np.float64), timestamp=timestamp)

    @classmethod
    def from_xy(cls, xy: Any, tag: PointTag, timestamp: float) -> PointCloud:
        """Build a PointCloud from (N, 2) [x, y] points sharing one tag and timestamp."""
        ts = _to_finite_float(timestamp, "timestamp")
        tag_val = float(PointTag(tag))
        arr = np.asarray(xy, dtype=np.float64)

        if arr.size == 0:
            if arr.ndim == 2 and arr.shape[1] != 2:
                raise ValueError(f"xy must have shape (N, 2), got {arr.shape}")
            return cls.empty(ts)
        if arr.ndim != 2 or arr.shape[1] != 2:
            raise ValueError(f"xy must have shape (N, 2), got {arr.shape}")
        if not np.isfinite(arr).all():
            raise ValueError("xy must contain only finite values")

        pts = np.empty((arr.shape[0], 4), dtype=np.float64)
        pts[:, :2] = arr
        pts[:, 2] = tag_val
        pts[:, 3] = ts
        return cls(points=pts, timestamp=ts)


@dataclass(frozen=True)
class GoalObservation:
    """Latest flat-floor ArUco marker observation in the body-center frame."""

    detected: bool
    x: float | None = None
    y: float | None = None
    marker_id: int | None = None
    timestamp: float = 0.0

    def __post_init__(self) -> None:
        if not isinstance(self.detected, (bool, np.bool_)):
            raise TypeError(f"detected must be a bool, got {self.detected!r}")
        det = bool(self.detected)
        ts = _to_finite_float(self.timestamp, "timestamp")

        if det:
            if self.x is None or self.y is None:
                raise ValueError("x and y are required when detected is True")
            gx: float | None = _to_finite_float(self.x, "x")
            gy: float | None = _to_finite_float(self.y, "y")
            mid: int | None = _to_marker_id(self.marker_id)
        else:
            gx = None
            gy = None
            mid = None

        object.__setattr__(self, "detected", det)
        object.__setattr__(self, "x", gx)
        object.__setattr__(self, "y", gy)
        object.__setattr__(self, "marker_id", mid)
        object.__setattr__(self, "timestamp", ts)

    @classmethod
    def not_detected(cls, timestamp: float = 0.0) -> GoalObservation:
        """Return a negative observation carrying a fresh camera frame timestamp."""
        return cls(
            detected=False,
            x=None,
            y=None,
            marker_id=None,
            timestamp=timestamp,
        )


@dataclass(frozen=True)
class ImuReading:
    """Gravity-relative orientation [rad] and body angular rates [rad/s]."""

    roll: float
    pitch: float
    yaw: float
    wx: float = 0.0
    wy: float = 0.0
    wz: float = 0.0
    timestamp: float = 0.0

    def __post_init__(self) -> None:
        for name in ("roll", "pitch", "yaw", "wx", "wy", "wz", "timestamp"):
            object.__setattr__(self, name, _to_finite_float(getattr(self, name), name))


@dataclass(frozen=True)
class OdomPose:
    """pose snapshot [x, y, z, roll, pitch, yaw, t].

    Positions in meters, angles in radians (+yaw CCW), and ``timestamp`` in
    seconds on the RPi monotonic clock (overwritten on arrival after verifying
    the ESP32's local timestamp advanced).
    """

    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float
    timestamp: float

    def __post_init__(self) -> None:
        for name in ("x", "y", "z", "roll", "pitch", "yaw", "timestamp"):
            object.__setattr__(self, name, _to_finite_float(getattr(self, name), name))


@dataclass(frozen=True)
class MotionCommand:
    """Tagged planar velocity command dispatched to Motion Gate / Locomotion."""

    forward_m_s: float = 0.0
    turn_rad_s: float = 0.0
    timestamp: float = 0.0
    source: str = "AUTONOMOUS"

    def __post_init__(self) -> None:
        object.__setattr__(
            self, "forward_m_s", _to_finite_float(self.forward_m_s, "forward_m_s")
        )
        object.__setattr__(
            self, "turn_rad_s", _to_finite_float(self.turn_rad_s, "turn_rad_s")
        )
        object.__setattr__(
            self, "timestamp", _to_finite_float(self.timestamp, "timestamp")
        )
        if not isinstance(self.source, str) or not self.source.strip():
            raise ValueError(f"source must be a non-empty string, got {self.source!r}")
        object.__setattr__(self, "source", self.source.strip())


class NavState(Enum):
    INACTIVE = "INACTIVE"
    SEARCH = "SEARCH"
    APPROACH = "APPROACH"
    GOAL_REACHED = "GOAL_REACHED"
    GOAL_BLOCKED = "GOAL_BLOCKED"
    FAULT_STOP = "FAULT_STOP"


@dataclass(frozen=True)
class TelemetryPacket:
    point_cloud: PointCloud
    motion_command: MotionCommand | None = None
    nav_state: NavState | None = None
    goal: GoalObservation | None = None
    remembered_goal: GoalObservation | None = None
    phase: str | None = None
    arena: dict | None = None  # Phase 2 coverage snapshot from the Pi


class SystemState(Enum):
    """Top-level mode controlled by the SystemCoordinator FSM."""

    IDLE = "IDLE"
    AUTONOMOUS_SEARCH = "AUTONOMOUS_SEARCH"
    MANUAL_GOAL = "MANUAL_GOAL"
    MANUAL_TELEOP = "MANUAL_TELEOP"
    SEQUENCE = "SEQUENCE"
    FAULT_STOP = "FAULT_STOP"


class TaskAction(Enum):
    """Control action submitted to the SystemCoordinator."""

    START = "START"
    STOP = "STOP"


class SystemEvent(Enum):
    """Status event emitted by the SystemCoordinator on each tick."""

    IDLE = "IDLE"
    RUNNING = "RUNNING"
    COMPLETED = "COMPLETED"
    STOPPED = "STOPPED"
    REJECTED = "REJECTED"
    FAULT = "FAULT"


_ACTIVE_TARGET_STATES: frozenset[SystemState] = frozenset(
    {
        SystemState.AUTONOMOUS_SEARCH,
        SystemState.MANUAL_GOAL,
        SystemState.MANUAL_TELEOP,
        SystemState.SEQUENCE,
    }
)


@dataclass(frozen=True)
class TaskRequest:
    """Validated user/interface request to start or stop a coordinator task."""

    action: TaskAction
    target_state: SystemState | None = None
    distance_m: float = 0.0
    angle_rad: float = 0.0
    speed_m_s: float | None = None
    turn_rad_s: float | None = None
    use_odometry: bool = False
    timestamp: float = 0.0
    duration_s: float | None = None
    use_odom_yaw: bool | None = None
    sequence_steps: tuple[dict[str, Any], ...] | None = None
    sequence_repeat: int = 1
    sequence_max_duration_s: float | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.action, TaskAction):
            raise TypeError(f"action must be a TaskAction, got {self.action!r}")

        if self.action == TaskAction.START:
            if (
                not isinstance(self.target_state, SystemState)
                or self.target_state not in _ACTIVE_TARGET_STATES
            ):
                raise ValueError(
                    "target_state for START must be one of "
                    "AUTONOMOUS_SEARCH, MANUAL_GOAL, MANUAL_TELEOP, or SEQUENCE, "
                    f"got {self.target_state!r}"
                )
            target: SystemState | None = self.target_state
        else:
            target = None

        dist = _to_finite_float(self.distance_m, "distance_m")
        angle = _to_finite_float(self.angle_rad, "angle_rad")

        speed: float | None
        if self.speed_m_s is not None:
            speed = _to_finite_float(self.speed_m_s, "speed_m_s")
            if speed <= 0.0:
                raise ValueError(f"speed_m_s must be > 0, got {speed!r}")
        else:
            speed = None

        turn: float | None
        if self.turn_rad_s is not None:
            turn = _to_finite_float(self.turn_rad_s, "turn_rad_s")
            if turn <= 0.0:
                raise ValueError(f"turn_rad_s must be > 0, got {turn!r}")
        else:
            turn = None

        if not isinstance(self.use_odometry, (bool, np.bool_)):
            raise TypeError(f"use_odometry must be a bool, got {self.use_odometry!r}")
        use_odom = bool(self.use_odometry)
        ts = _to_finite_float(self.timestamp, "timestamp")

        duration: float | None
        if self.duration_s is not None:
            duration = _to_finite_float(self.duration_s, "duration_s")
            if duration <= 0.0:
                raise ValueError(f"duration_s must be > 0, got {duration!r}")
        else:
            duration = None

        use_yaw: bool | None
        if self.use_odom_yaw is not None:
            if not isinstance(self.use_odom_yaw, (bool, np.bool_)):
                raise TypeError(
                    f"use_odom_yaw must be a bool or None, got {self.use_odom_yaw!r}"
                )
            use_yaw = bool(self.use_odom_yaw)
        else:
            use_yaw = None

        seq_steps: tuple[dict[str, Any], ...] | None
        if self.sequence_steps is not None:
            if not isinstance(self.sequence_steps, (tuple, list)):
                raise TypeError(
                    f"sequence_steps must be a tuple/list of dicts, got {type(self.sequence_steps).__name__}"
                )
            if any(not isinstance(step, dict) for step in self.sequence_steps):
                raise TypeError("each entry in sequence_steps must be a dict")
            seq_steps = tuple(dict(step) for step in self.sequence_steps)
        else:
            seq_steps = None

        if isinstance(self.sequence_repeat, (bool, np.bool_)) or not isinstance(
            self.sequence_repeat, (int, np.integer)
        ):
            raise TypeError(
                f"sequence_repeat must be an int, got {self.sequence_repeat!r}"
            )
        seq_repeat = int(self.sequence_repeat)
        if seq_repeat < 1:
            raise ValueError(f"sequence_repeat must be >= 1, got {seq_repeat!r}")

        seq_max_dur: float | None
        if self.sequence_max_duration_s is not None:
            seq_max_dur = _to_finite_float(
                self.sequence_max_duration_s, "sequence_max_duration_s"
            )
            if seq_max_dur <= 0.0:
                raise ValueError(
                    f"sequence_max_duration_s must be > 0, got {seq_max_dur!r}"
                )
        else:
            seq_max_dur = None

        object.__setattr__(self, "target_state", target)
        object.__setattr__(self, "distance_m", dist)
        object.__setattr__(self, "angle_rad", angle)
        object.__setattr__(self, "speed_m_s", speed)
        object.__setattr__(self, "turn_rad_s", turn)
        object.__setattr__(self, "use_odometry", use_odom)
        object.__setattr__(self, "timestamp", ts)
        object.__setattr__(self, "duration_s", duration)
        object.__setattr__(self, "use_odom_yaw", use_yaw)
        object.__setattr__(self, "sequence_steps", seq_steps)
        object.__setattr__(self, "sequence_repeat", seq_repeat)
        object.__setattr__(self, "sequence_max_duration_s", seq_max_dur)

    @classmethod
    def stop(cls, timestamp: float = 0.0) -> TaskRequest:
        """Create a validated STOP request."""
        return cls(action=TaskAction.STOP, target_state=None, timestamp=timestamp)

    @classmethod
    def start(
        cls,
        target_state: SystemState,
        distance_m: float = 0.0,
        angle_rad: float = 0.0,
        speed_m_s: float | None = None,
        turn_rad_s: float | None = None,
        use_odometry: bool = False,
        timestamp: float = 0.0,
        duration_s: float | None = None,
        use_odom_yaw: bool | None = None,
        sequence_steps: tuple[dict[str, Any], ...] | None = None,
        sequence_repeat: int = 1,
        sequence_max_duration_s: float | None = None,
    ) -> TaskRequest:
        """Create a validated START request for an active system task."""
        return cls(
            action=TaskAction.START,
            target_state=target_state,
            distance_m=distance_m,
            angle_rad=angle_rad,
            speed_m_s=speed_m_s,
            turn_rad_s=turn_rad_s,
            use_odometry=use_odometry,
            timestamp=timestamp,
            duration_s=duration_s,
            use_odom_yaw=use_odom_yaw,
            sequence_steps=sequence_steps,
            sequence_repeat=sequence_repeat,
            sequence_max_duration_s=sequence_max_duration_s,
        )


@dataclass(frozen=True)
class SystemStatus:
    """Immutable coordinator status snapshot emitted on every step."""

    state: SystemState
    event: SystemEvent
    message: str = ""
    nav_state: NavState | None = None
    timestamp: float = 0.0

    def __post_init__(self) -> None:
        if not isinstance(self.state, SystemState):
            raise TypeError(f"state must be a SystemState, got {self.state!r}")
        if not isinstance(self.event, SystemEvent):
            raise TypeError(f"event must be a SystemEvent, got {self.event!r}")
        if not isinstance(self.message, str):
            raise TypeError(f"message must be a str, got {self.message!r}")
        if self.nav_state is not None and not isinstance(self.nav_state, NavState):
            raise TypeError(
                f"nav_state must be a NavState or None, got {self.nav_state!r}"
            )
        ts = _to_finite_float(self.timestamp, "timestamp")
        object.__setattr__(self, "timestamp", ts)
