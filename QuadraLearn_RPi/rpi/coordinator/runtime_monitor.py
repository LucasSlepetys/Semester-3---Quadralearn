"""Operation events and the sensor checks for an armed autonomous mission."""
from __future__ import annotations

import logging
import math
import threading
from collections import deque
from typing import Any

try:
    from ..contracts import MotionCommand, OdomPose
except ImportError:
    from rpi.contracts import MotionCommand, OdomPose

_LOGGER = logging.getLogger(__name__)


class OperationLog:
    """Keep transient events through subsequent idle ticks and missed UDP frames."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._events: deque[dict[str, Any]] = deque(maxlen=32)
        self._previous: dict[str, str] = {}
        self._serial = 0

    def report(self, channel: str, message: str, *, error: bool = False) -> None:
        with self._lock:
            if self._previous.get(channel) == message:
                return
            self._previous[channel] = message
            if not message:
                return
            self._serial += 1
            self._events.append(dict(id=self._serial, channel=channel, message=message, error=error))
        _LOGGER.log(logging.WARNING if error else logging.INFO, "[%s] %s", channel, message)

    def snapshot(self) -> list[dict[str, Any]]:
        with self._lock:
            return list(self._events)


class OperatorWatch:
    """Track only the console that launched this search. Legacy callers can run unattended."""

    def __init__(self, timeout_s: float) -> None:
        self.timeout_s = timeout_s
        self._lock = threading.Lock()
        self._owner: str | None = None
        self._last = 0.0

    def begin(self, owner: str | None, now: float) -> None:
        with self._lock:
            self._owner, self._last = owner, now

    def poll(self, owner: str | None, now: float) -> None:
        with self._lock:
            if owner and self._owner == owner:
                self._last = now

    def expired(self, now: float) -> bool:
        with self._lock:
            return self._owner is not None and now - self._last > self.timeout_s


class SearchChecks:
    """Runs on the Pi coordinator thread. No sensor I/O or waiting here."""

    def __init__(self) -> None:
        self._pan: deque[tuple[float, float]] = deque(maxlen=90)
        self._started: float | None = None
        self._progress: tuple[float, OdomPose] | None = None
        self._epoch: int | None = None
        self._armed = False

    def begin(self, now: float) -> None:
        self._started = now
        self._pan.clear()
        self._progress = None
        self._epoch = None
        self._armed = False

    def check(self, now: float, esp: Any, status: dict, camera_age: float,
              camera_error: str | None, odom: OdomPose | None, lidar: Any,
              use_odom: bool, use_luna: bool, previous: MotionCommand | None,
              *, max_camera_age: float, phase2: bool = False) -> tuple[str, str]:
        """Return (temporary hold, latched fault). Empty space is a valid LiDAR frame."""
        if self._started is None:
            self.begin(now)
        assert self._started is not None
        if status.get("start_active") is not True:
            if self._armed:
                return "", "ESP32 Start switched off during autonomous motion"
            return "ESP32 Start acknowledgement", ""
        self._armed = True
        if camera_error or not -0.05 <= camera_age <= max_camera_age:
            return camera_error or "fresh camera frames", ""
        if not use_luna:
            return "", "Autonomous search requires --enable-luna"
        if getattr(esp, "get_imu", lambda: None)() is None:
            return "fresh IMU data", ""
        if use_odom and odom is None:
            return "floor odometry", ""
        epoch = getattr(esp, "odom_reset_epoch", None)
        if use_odom and epoch is not None:
            if self._epoch is not None and self._epoch != epoch:
                return "", "Odometry reset during search. Stop and restart the task"
            self._epoch = epoch
        if lidar is None:
            return "fresh TF-Luna data", ""
        pan = getattr(esp, "luna_pan", None)
        if pan is None or not pan[2] or now - pan[0] > 0.85:
            return "TF-Luna sweep feedback", ""
        if not self._pan or pan[0] > self._pan[-1][0]:
            self._pan.append((pan[0], pan[1]))
        window = 4.5 if phase2 else 3.6
        while self._pan and self._pan[0][0] < now - window:
            self._pan.popleft()
        if now - self._started >= (4.1 if phase2 else 3.1):
            angles = [angle for _, angle in self._pan]
            if not angles or min(angles) > -0.20 or max(angles) < 0.20:
                return "TF-Luna pan to cover both sides", ""
        # Phase 2 responds to weak measured travel with a heading change.
        if phase2 or previous is None or previous.forward_m_s < 0.03 or not use_odom or odom is None:
            self._progress = None
        elif self._progress is None:
            self._progress = now, odom
        elif now - self._progress[0] >= 2.5:
            start = self._progress[1]
            progress = ((odom.x - start.x) * math.cos(start.yaw)
                        + (odom.y - start.y) * math.sin(start.yaw))
            if progress < 0.015:
                return "", "Forward command but no odometry progress for 2.5 s. Check feet and odometry"
            self._progress = now, odom
        return "", ""
