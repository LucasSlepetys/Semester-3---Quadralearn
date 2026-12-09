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
    FAULT_STOP = "FAULT_STOP"


@dataclass(frozen=True)
class TelemetryPacket:
    point_cloud: PointCloud
    motion_command: MotionCommand | None = None
    nav_state: NavState | None = None
    goal: GoalObservation | None = None
