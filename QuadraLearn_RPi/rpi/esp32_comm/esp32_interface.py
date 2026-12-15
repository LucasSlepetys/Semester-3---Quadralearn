from __future__ import annotations

import math
import queue
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Callable, Protocol

import numpy as np

try:
    from ..contracts import ImuReading, MotionCommand, OdomPose, PointCloud, PointTag
except ImportError:
    from rpi.contracts import (  # pyright: ignore[reportMissingImports]
        ImuReading,
        MotionCommand,
        OdomPose,
        PointCloud,
        PointTag,
    )

__all__ = [
    "Esp32Interface",
    "Esp32InterfaceConfig",
    "RobotClientProtocol",
]

_MOTION_EPS = 1e-4
_MAX_LIDAR_INBOX_POINTS = 256


class RobotClientProtocol(Protocol):
    """Minimal interface satisfied by both RobotClient and PC unit-test fakes."""

    def connect(self) -> None: ...
    def close(self) -> None: ...
    def get_imu(self) -> dict[str, Any]: ...
    def latest_status(self) -> tuple[dict[str, Any], float]: ...
    def request(
        self, module: str, command: str, params: dict[str, Any] | None = None
    ) -> dict[str, Any]: ...


def _to_finite_float(value: Any) -> float | None:
    if value is None or isinstance(value, (bool, np.bool_)):
        return None
    if not isinstance(value, (int, float, np.integer, np.floating)):
        return None
    try:
        num = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return num if math.isfinite(num) else None


def _to_nonneg_int(value: Any) -> int | None:
    num = _to_finite_float(value)
    if num is None or num < 0.0 or math.floor(num) != num:
        return None
    return int(num)


@dataclass(frozen=True)
class Esp32InterfaceConfig:
    """Polling rates, freshness thresholds, and feature toggles for Esp32Interface."""

    poll_hz: float = 15.0
    max_esp_age_us: int = 250_000
    max_cache_age_s: float = 0.80
    enable_imu: bool = True
    enable_odometry: bool = True
    enable_luna: bool = False
    luna_poll_divider: int = 2

    def __post_init__(self) -> None:
        poll_hz = _to_finite_float(self.poll_hz)
        if poll_hz is None or poll_hz <= 0.0:
            raise ValueError(f"poll_hz must be finite and > 0, got {self.poll_hz!r}")
        max_cache = _to_finite_float(self.max_cache_age_s)
        if max_cache is None or max_cache <= 0.0:
            raise ValueError(
                f"max_cache_age_s must be finite and > 0, got {self.max_cache_age_s!r}"
            )
        if isinstance(self.max_esp_age_us, bool) or not isinstance(
            self.max_esp_age_us, int
        ):
            raise TypeError(
                f"max_esp_age_us must be an int, got {self.max_esp_age_us!r}"
            )
        if self.max_esp_age_us <= 0:
            raise ValueError(f"max_esp_age_us must be > 0, got {self.max_esp_age_us!r}")
        if isinstance(self.luna_poll_divider, bool) or not isinstance(
            self.luna_poll_divider, int
        ):
            raise TypeError(
                f"luna_poll_divider must be an int, got {self.luna_poll_divider!r}"
            )
        if self.luna_poll_divider < 1:
            raise ValueError(
                f"luna_poll_divider must be >= 1, got {self.luna_poll_divider!r}"
            )
        for flag_name in ("enable_imu", "enable_odometry", "enable_luna"):
            if not isinstance(getattr(self, flag_name), bool):
                raise TypeError(
                    f"{flag_name} must be a bool, got {getattr(self, flag_name)!r}"
                )
        object.__setattr__(self, "poll_hz", poll_hz)
        object.__setattr__(self, "max_cache_age_s", max_cache)


@dataclass
class _PendingCommand:
    module: str
    command: str
    params: dict[str, Any]
    done: threading.Event = field(default_factory=threading.Event)
    accepted: bool = False
    code: str = "NOT_EXECUTED"
    request_id: int | None = None
    cancelled: bool = False


class Esp32Interface:
    """Single-owner background adapter around RobotClient for RPi telemetry & locomotion.

    All UART requests run sequentially on one daemon thread so callers on the
    10 Hz coordinator loop and CameraInterface thread read cached immutable
    snapshots and enqueue latest-wins motion commands without blocking on UART.
    """

    def __init__(
        self,
        client: RobotClientProtocol,
        config: Esp32InterfaceConfig | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._client = client
        self.config = config if config is not None else Esp32InterfaceConfig()
        self._clock = clock
        self._period_s = 1.0 / self.config.poll_hz

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._cmd_queue: queue.Queue[_PendingCommand] = queue.Queue()

        self._healthy: bool = False
        self._last_error: str | None = None
        self._last_motion_error: str | None = None

        self._latest_imu: ImuReading | None = None
        self._imu_ref_epoch: int | None = None

        self._latest_odom: OdomPose | None = None
        self._odom_reset_epoch: int | None = None
        self._last_odom_esp_us: int | None = None

        self._latest_lidar: PointCloud | None = None
        self._lidar_inbox: deque[tuple[float, float, float, float]] = deque(
            maxlen=_MAX_LIDAR_INBOX_POINTS
        )
        self._last_lidar_valid_ts: float | None = None

        self._pending_motion: tuple[float, float] | None = None
        self._inflight_motion: tuple[float, float] | None = None
        self._motion_at: float | None = None
        self._motion_watchdog = False
        self._sensor_status: dict[str, str] = {}
        self._luna_pan: tuple[float, float, bool] | None = None
        self._last_sent_motion: tuple[float, float] | None = None

    @classmethod
    def from_port(
        cls,
        port: str,
        baud: int = 115200,
        config: Esp32InterfaceConfig | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> Esp32Interface:
        """Create an Esp32Interface backed by the production RobotClient."""
        robot_client_cls: Any = None
        try:
            from .robot_client import RobotClient as _RobotClient

            robot_client_cls = _RobotClient
        except ImportError:
            try:
                from rpi.esp32_comm.robot_client import (  # pyright: ignore[reportMissingImports]
                    RobotClient as _RobotClient,
                )

                robot_client_cls = _RobotClient
            except ImportError as exc:
                raise ImportError(
                    "Could not import RobotClient from rpi.esp32_comm.robot_client."
                ) from exc

        return cls(client=robot_client_cls(port, baud=baud), config=config, clock=clock)

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def start(self) -> None:
        """Connect RobotClient and start the background sensor polling thread."""
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._healthy = False
            self._last_error = None
            self._last_motion_error = None
            self._latest_imu = None
            self._latest_odom = None
            self._latest_lidar = None
            self._lidar_inbox.clear()
            self._last_lidar_valid_ts = None
            self._last_odom_esp_us = None
            self._inflight_motion = None
            self._motion_at = None
            self._motion_watchdog = False
            self._sensor_status.clear()
            self._luna_pan = None
            self._pending_motion = None
            self._last_sent_motion = None
            self._fail_pending_commands_locked("STOPPED")

        try:
            self._client.connect()
        except Exception as exc:
            with self._lock:
                self._last_error = f"Connect failed: {exc}"
            raise

        with self._lock:
            self._fail_pending_commands_locked("STOPPED")
            self._stop.clear()
            self._healthy = True
            self._thread = threading.Thread(
                target=self._poll_loop, name="Esp32Interface", daemon=True
            )
            self._thread.start()

    def stop(self) -> None:
        """Stop the polling thread, unblock pending commands, and close UART."""
        with self._lock:
            self._stop.set()
            self._pending_motion = None
            self._last_sent_motion = None
            self._fail_pending_commands_locked("STOPPED")
            thread = self._thread

        try:
            if thread is not None:
                thread.join(timeout=0.5)
                if thread.is_alive():
                    try:
                        self._client.close()
                    finally:
                        thread.join(timeout=2.0)
                else:
                    self._client.close()
            else:
                self._client.close()
        finally:
            with self._lock:
                if thread is None or not thread.is_alive():
                    self._thread = None
                self._healthy = False
                self._latest_lidar = None
                self._lidar_inbox.clear()
                self._last_lidar_valid_ts = None

    def __enter__(self) -> Esp32Interface:
        self.start()
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.stop()

    # ------------------------------------------------------------------
    # Non-blocking getters & diagnostics
    # ------------------------------------------------------------------

    @property
    def is_healthy(self) -> bool:
        with self._lock:
            return self._healthy

    @property
    def last_error(self) -> str | None:
        with self._lock:
            return self._last_error

    @property
    def last_motion_error(self) -> str | None:
        with self._lock:
            return self._last_motion_error

    @property
    def odom_reset_epoch(self) -> int | None:
        with self._lock:
            return self._odom_reset_epoch

    @property
    def imu_reference_epoch(self) -> int | None:
        with self._lock:
            return self._imu_ref_epoch

    def _is_fresh(self, sample_ts: float) -> bool:
        return (self._clock() - sample_ts) <= self.config.max_cache_age_s

    def get_locomotion_status(self) -> tuple[dict[str, Any], float] | None:
        """Return (copied status dict, age_s) from RobotClient's async cache, or None."""
        if not self.is_healthy:
            return None
        try:
            return self._client.latest_status()
        except Exception:
            return None

    @property
    def sensor_status(self) -> dict[str, str]:
        with self._lock:
            return dict(self._sensor_status)

    @property
    def luna_pan(self) -> tuple[float, float, bool] | None:
        with self._lock:
            return self._luna_pan

    def _record_sensor(self, name: str, reply: dict[str, Any]) -> None:
        data = reply.get("data")
        if not reply.get("accepted"):
            msg = str(reply.get("code", "REJECTED"))
        elif not isinstance(data, dict):
            msg = "MALFORMED_REPLY"
        elif name == "imu":
            errors = []
            for axis in ("roll", "pitch", "yaw"):
                rec = data.get(axis)
                quality = rec.get("quality") if isinstance(rec, dict) else None
                if quality != "VALID":
                    errors.append(f"{axis} {quality or 'unavailable'}")
            msg = ", ".join(errors) or "OK"
        else:
            msg = str(data.get("status") or data.get("quality", "MISSING"))
            if msg == "VALID":
                msg = "OK"
        with self._lock:
            self._sensor_status[name] = msg

    def get_imu(self) -> ImuReading | None:
        """Return latest fresh ImuReading, or None if unavailable or stale."""
        with self._lock:
            imu = self._latest_imu
        if imu is None or not self._is_fresh(imu.timestamp):
            return None
        return imu

    def get_tilt_rad(self) -> tuple[float, float]:
        """Non-blocking imu_provider for CameraInterface: always returns (roll, pitch) [rad]."""
        imu = self.get_imu()
        if imu is None:
            return (0.0, 0.0)
        return (imu.roll, imu.pitch)

    def get_odom(self) -> OdomPose | None:
        """Return latest fresh OdomPose, or None if waiting for floor, unavailable, or stale."""
        with self._lock:
            odom = self._latest_odom
        if odom is None or not self._is_fresh(odom.timestamp):
            return None
        return odom

    def _prune_stale_lidar_inbox_locked(self, now: float) -> None:
        if not self._lidar_inbox:
            return
        max_age = self.config.max_cache_age_s
        if all((now - row[3]) <= max_age for row in self._lidar_inbox):
            return
        fresh_rows = [row for row in self._lidar_inbox if (now - row[3]) <= max_age]
        self._lidar_inbox.clear()
        self._lidar_inbox.extend(fresh_rows)

    def take_lidar_cloud(self) -> PointCloud | None:
        """Atomically drain queued LiDAR points since the last take.

        Returns None if LiDAR is unavailable or stale, PointCloud.empty(ts) if
        the sensor is fresh with 0 fresh obstacle hits since the last drain, or
        a PointCloud preserving each drained batch's exact sample timestamp in
        column 3.
        """
        with self._lock:
            now = self._clock()
            max_age = self.config.max_cache_age_s
            last_ts = self._last_lidar_valid_ts
            if last_ts is None or (now - last_ts) > max_age:
                self._lidar_inbox.clear()
                return None
            rows = [row for row in self._lidar_inbox if (now - row[3]) <= max_age]
            self._lidar_inbox.clear()
        if not rows:
            return PointCloud.empty(last_ts)
        return PointCloud(
            points=np.asarray(rows, dtype=np.float64),
            timestamp=last_ts,
        )

    def get_lidar_cloud(self) -> PointCloud | None:
        """Non-destructive peek of the latest fresh LiDAR batch, or None if stale/unavailable."""
        with self._lock:
            last_ts = self._last_lidar_valid_ts
            cloud = self._latest_lidar
        if last_ts is None or not self._is_fresh(last_ts):
            return None
        if cloud is None:
            return PointCloud.empty(last_ts)
        return cloud

    # ------------------------------------------------------------------
    # Non-blocking locomotion sink (for SystemCoordinator)
    # ------------------------------------------------------------------

    def send_motion_command(self, cmd: MotionCommand) -> None:
        """Non-blocking locomotion_sink for SystemCoordinator (latest-wins).

        Forwards (forward_m_s, turn_rad_s) to ESP32 locomotion/set_motion on the
        background worker thread whenever velocity changes or returns to zero.
        """
        if self._stop.is_set() or not self.is_healthy:
            return
        fwd = float(cmd.forward_m_s)
        yaw = float(cmd.turn_rad_s)
        if not (math.isfinite(fwd) and math.isfinite(yaw)):
            return
        with self._lock:
            if self._stop.is_set() or not self._healthy:
                return
            # A zero arriving while a nonzero request is in flight must not be
            # discarded just because the previous *acknowledged* value was zero.
            self._motion_at = self._clock()
            if self._motion_watchdog and (fwd or yaw):
                return
            ref = self._pending_motion or self._inflight_motion or self._last_sent_motion
            if ref is not None:
                same_vals = (
                    abs(fwd - ref[0]) <= _MOTION_EPS
                    and abs(yaw - ref[1]) <= _MOTION_EPS
                )
                is_exact_zero_transition = (
                    fwd == 0.0 and yaw == 0.0 and (ref[0] != 0.0 or ref[1] != 0.0)
                )
                if same_vals and not is_exact_zero_transition:
                    return
            self._pending_motion = (fwd, yaw)

    # ------------------------------------------------------------------
    # Serialized command requests
    # ------------------------------------------------------------------

    def _send_command(
        self,
        module: str,
        command: str,
        params: dict[str, Any] | None = None,
        timeout_s: float = 2.0,
    ) -> _PendingCommand:
        pending = _PendingCommand(
            module=module,
            command=command,
            params={} if params is None else dict(params),
        )
        with self._lock:
            if self._stop.is_set() or not self._healthy:
                pending.accepted = False
                pending.code = "NOT_CONNECTED"
                return pending
            self._cmd_queue.put(pending)
        try:
            finished = pending.done.wait(timeout=max(0.0, float(timeout_s)))
        except BaseException:
            with self._lock:
                if not pending.done.is_set():
                    pending.cancelled = True
                    pending.accepted = False
                    pending.code = "CANCELLED"
            raise
        if not finished:
            with self._lock:
                if pending.done.is_set():
                    return pending
                pending.cancelled = True
                pending.accepted = False
                pending.code = "TIMEOUT"
        return pending

    def _wait_for_operation_completion(
        self, command: str, request_id: int, timeout_s: float
    ) -> tuple[bool, str]:
        """Poll RobotClient's async status cache on the caller thread until completion.

        Uses wall-clock monotonic time so waiting remains bounded even with a
        manual test clock, and exits immediately if stop() or link loss occurs.
        """
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        while True:
            if self._stop.is_set():
                return (False, "STOPPED")
            if not self.is_healthy:
                return (False, "LINK_LOST")

            status_pair = self.get_locomotion_status()
            if status_pair is not None:
                status, _ = status_pair
                cmd_map = status.get("command")
                records = cmd_map.get(command) if isinstance(cmd_map, dict) else None
                if isinstance(records, dict):
                    for key in ("latest", "last_finished"):
                        record = records.get(key)
                        if not isinstance(record, dict):
                            continue
                        if record.get("request_id") != request_id:
                            continue
                        result = record.get("result")
                        if result == "OP_COMPLETED":
                            return (True, str(record.get("code") or "OP_COMPLETED"))
                        if result in ("OP_FAILED", "OP_INTERRUPTED", "OP_SUPERSEDED"):
                            rec_code = record.get("code", "UNKNOWN")
                            return (False, f"{result}:{rec_code}")

            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return (False, "WAIT_TIMEOUT")
            self._stop.wait(min(0.02, remaining))

    def request_prepare(
        self,
        wait: bool = True,
        timeout_s: float = 20.0,
        request_timeout_s: float = 2.0,
    ) -> tuple[bool, str]:
        """Move smoothly to standing stance (operator must support robot first)."""
        pending = self._send_command(
            "locomotion", "prepare", {}, timeout_s=request_timeout_s
        )
        if not pending.accepted:
            return (False, pending.code)
        if not wait or "ALREADY_" in pending.code:
            return (True, pending.code)
        if pending.request_id is None:
            return (False, "MISSING_REQUEST_ID")
        return self._wait_for_operation_completion(
            "prepare", pending.request_id, timeout_s=timeout_s
        )

    def request_confirm_on_floor(self, timeout_s: float = 2.0) -> tuple[bool, str]:
        """Confirm robot placement on the floor (unlocks grounded stance & odometry)."""
        pending = self._send_command(
            "locomotion", "confirm_on_floor", {}, timeout_s=timeout_s
        )
        return (pending.accepted, pending.code)

    def request_set_motion(
        self,
        forward_m_s: float,
        yaw_rate_rad_s: float,
        timeout_s: float = 2.0,
    ) -> tuple[bool, str]:
        """Send one synchronous locomotion/set_motion command via the worker thread."""
        fwd = _to_finite_float(forward_m_s)
        yaw = _to_finite_float(yaw_rate_rad_s)
        if fwd is None or yaw is None:
            return (False, "INVALID_ARGUMENT")
        with self._lock:
            self._pending_motion = None
        pending = self._send_command(
            "locomotion",
            "set_motion",
            {"forward_m_s": fwd, "yaw_rate_rad_s": yaw},
            timeout_s=timeout_s,
        )
        if pending.accepted:
            with self._lock:
                self._last_sent_motion = (fwd, yaw)
                self._last_motion_error = None
        return (pending.accepted, pending.code)

    def request_set_posture(
        self,
        height_m: float,
        roll_rad: float,
        pitch_rad: float,
        timeout_s: float = 2.0,
    ) -> tuple[bool, str]:
        """Send one synchronous locomotion/set_posture command (absolute height_m)."""
        h = _to_finite_float(height_m)
        r = _to_finite_float(roll_rad)
        p = _to_finite_float(pitch_rad)
        if h is None or r is None or p is None:
            return (False, "INVALID_ARGUMENT")
        pending = self._send_command(
            "locomotion",
            "set_posture",
            {"height_m": h, "roll_rad": r, "pitch_rad": p},
            timeout_s=timeout_s,
        )
        return (pending.accepted, pending.code)

    @property
    def trot_settings(self) -> dict[str, Any]:
        """Read the limits learned by RobotClient.connect from system/get_info."""
        settings = getattr(self._client, "info", {}).get("trot_settings")
        return dict(settings) if isinstance(settings, dict) else {}

    def request_select_gait(self, gait: str, timeout_s: float = 2.0) -> tuple[bool, str]:
        """Queue one acknowledged command. The firmware owns the Start/Stop lock."""
        if gait not in ("crawl", "trot"):
            return False, "BAD_GAIT"
        pending = self._send_command(
            "locomotion", "select_gait", {"gait": gait}, timeout_s=timeout_s
        )
        return pending.accepted, pending.code

    def request_start(self, timeout_s: float = 2.0) -> tuple[bool, str]:
        """Enable walking with the latest motion request (requires floor confirmed)."""
        pending = self._send_command("locomotion", "start", {}, timeout_s=timeout_s)
        return (pending.accepted, pending.code)

    def request_pause_in_place(
        self,
        wait_landing: bool = True,
        timeout_s: float = 2.0,
        request_timeout_s: float = 2.0,
    ) -> tuple[bool, str]:
        """Zero motion and wait for swing landing without sending stop or disable_pwm."""
        ok, code = self.request_set_motion(0.0, 0.0, timeout_s=request_timeout_s)
        if not ok:
            return (False, code)
        if not wait_landing:
            return (True, "PAUSED_IN_PLACE")

        deadline = time.monotonic() + max(0.0, float(timeout_s))
        settled_states = (
            "STATE_STANDING",
            "STATE_DISABLED",
            "STATE_IDLE",
            "STATE_WAITING_FOR_FLOOR",
            "STATE_FAULT_HOLD",
        )
        while True:
            if self._stop.is_set():
                return (False, "STOPPED")
            if not self.is_healthy:
                return (False, "LINK_LOST")

            status_pair = self.get_locomotion_status()
            if status_pair is not None:
                status, _ = status_pair
                state = status.get("state")
                req = status.get("requested_motion")
                stale_walking = (
                    state == "STATE_WALKING"
                    and isinstance(req, dict)
                    and (
                        ((fwd := _to_finite_float(req.get("forward_m_s"))) is not None and fwd != 0.0)
                        or ((yaw := _to_finite_float(req.get("yaw_rate_rad_s"))) is not None and yaw != 0.0)
                    )
                )
                if not stale_walking:
                    if state in settled_states or status.get("start_active") is False:
                        return (True, "PAUSED_IN_PLACE")
                    legs = status.get("leg")
                    leg_iter = (
                        legs.values()
                        if isinstance(legs, dict) and len(legs) == 4
                        else (legs if isinstance(legs, list) and len(legs) == 4 else None)
                    )
                    if leg_iter is not None and all(
                        isinstance(leg, dict)
                        and leg.get("phase") in ("STANCE", "PHASE_STANCE")
                        for leg in leg_iter
                    ):
                        return (True, "PAUSED_IN_PLACE")

            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return (True, "PAUSE_SENT_LANDING_TIMEOUT")
            self._stop.wait(min(0.02, remaining))

    def request_stop(
        self,
        wait: bool = True,
        timeout_s: float = 15.0,
        request_timeout_s: float = 2.0,
    ) -> tuple[bool, str]:
        """Land and restore nominal stance; a new request_start() is required afterwards."""
        with self._lock:
            self._pending_motion = None
            self._last_sent_motion = None
        pending = self._send_command(
            "locomotion", "stop", {}, timeout_s=request_timeout_s
        )
        if not pending.accepted:
            return (False, pending.code)
        if not wait or "ALREADY_" in pending.code:
            return (True, pending.code)
        if pending.request_id is None:
            return (False, "MISSING_REQUEST_ID")
        return self._wait_for_operation_completion(
            "stop", pending.request_id, timeout_s=timeout_s
        )

    def request_disable_pwm(self, timeout_s: float = 2.0) -> tuple[bool, str]:
        """Disable servo PWM hold (operator must support robot first)."""
        with self._lock:
            self._pending_motion = None
            self._last_sent_motion = None
        pending = self._send_command(
            "locomotion", "disable_pwm", {}, timeout_s=timeout_s
        )
        return (pending.accepted, pending.code)

    def request_odometry_reset(self, timeout_s: float = 2.0) -> tuple[bool, str]:
        """Request ESP32 odometry/reset safely via the worker thread.

        Call while IDLE or at task entry (paired with ObstacleMemory.reset()).
        Returns (accepted, code), e.g. (True, "COMM_OK") or (False, "ODOM_NOT_ON_FLOOR").
        """
        pending = self._send_command("odometry", "reset", {}, timeout_s=timeout_s)
        return (pending.accepted, pending.code)

    def request_luna_start_sweep(self, timeout_s: float = 2.0) -> tuple[bool, str]:
        """Start continuous TF-Luna pan-servo sweeping via the worker thread."""
        pending = self._send_command("luna", "start_sweep", {}, timeout_s=timeout_s)
        return (pending.accepted, pending.code)

    def request_luna_stop_sweep(self, timeout_s: float = 2.0) -> tuple[bool, str]:
        """Stop TF-Luna pan-servo sweeping and return the pan servo to 0 rad."""
        pending = self._send_command("luna", "stop_sweep", {}, timeout_s=timeout_s)
        return (pending.accepted, pending.code)

    def request_luna_set_angle(
        self, angle_rad: float, timeout_s: float = 2.0
    ) -> tuple[bool, str]:
        """Stop sweeping and command a specific TF-Luna pan-servo angle [rad]."""
        angle = _to_finite_float(angle_rad)
        if angle is None:
            return (False, "INVALID_ARGUMENT")
        pending = self._send_command(
            "luna",
            "set_angle",
            {"angle_rad": angle},
            timeout_s=timeout_s,
        )
        return (pending.accepted, pending.code)

    # ------------------------------------------------------------------
    # Worker thread & reply parsers
    # ------------------------------------------------------------------

    def _fail_pending_commands_locked(self, code: str) -> None:
        while True:
            try:
                cmd = self._cmd_queue.get_nowait()
            except queue.Empty:
                return
            if not cmd.cancelled:
                cmd.accepted = False
                cmd.code = code
                cmd.done.set()

    def _fail_pending_commands(self, code: str) -> None:
        with self._lock:
            self._fail_pending_commands_locked(code)

    def _drain_commands(self) -> None:
        while not self._stop.is_set():
            try:
                cmd = self._cmd_queue.get_nowait()
            except queue.Empty:
                return
            with self._lock:
                if cmd.cancelled:
                    continue
                if self._stop.is_set():
                    cmd.accepted = False
                    cmd.code = "STOPPED"
                    cmd.done.set()
                    return
            try:
                reply = self._client.request(cmd.module, cmd.command, cmd.params)
            except Exception:
                with self._lock:
                    if not cmd.cancelled:
                        cmd.accepted = False
                        cmd.code = "LINK_LOST"
                        cmd.done.set()
                raise

            t_rx = self._clock()
            accepted = bool(reply.get("accepted", False))
            code = str(reply.get("code", "UNKNOWN"))
            req_id = reply.get("id")

            if accepted and cmd.module == "locomotion" and cmd.command in ("select_gait", "stop", "disable_pwm"):
                with self._lock:
                    self._motion_watchdog = False
                    self._motion_at = None
                    self._pending_motion = None
                    self._last_sent_motion = None
                    self._last_motion_error = None
            if accepted and cmd.module == "odometry" and cmd.command == "reset":
                data = reply.get("data")
                if isinstance(data, dict):
                    self._handle_odometry_data(data, t_rx)
            elif (
                accepted and cmd.module == "locomotion" and cmd.command == "disable_pwm"
            ):
                with self._lock:
                    self._latest_odom = None
                    self._pending_motion = None
                    self._last_sent_motion = None

            with self._lock:
                if not cmd.cancelled:
                    if isinstance(req_id, int) and not isinstance(req_id, bool):
                        cmd.request_id = req_id
                    cmd.accepted = accepted
                    cmd.code = code
                    cmd.done.set()

    def _flush_pending_motion(self) -> None:
        with self._lock:
            pending = self._pending_motion
            self._pending_motion = None
            # The serial heartbeat is independent of the coordinator thread.
            # Don't let that heartbeat sustain an old walking command on a stall.
            if (self._motion_at is not None and self._clock() - self._motion_at > 0.8
                    and any(pending or self._last_sent_motion or ())):
                pending = (0.0, 0.0)
                self._motion_watchdog = True
            self._inflight_motion = pending
        if pending is None:
            return
        fwd, yaw = pending
        reply = self._client.request(
            "locomotion",
            "set_motion",
            {"forward_m_s": fwd, "yaw_rate_rad_s": yaw},
        )
        with self._lock:
            self._inflight_motion = None
            if reply.get("accepted"):
                self._last_sent_motion = (fwd, yaw)
                self._last_motion_error = "COORDINATOR_TIMEOUT" if self._motion_watchdog else None
            else:
                self._last_motion_error = str(reply.get("code", "UNKNOWN"))

    def _service_controls(self) -> None:
        self._drain_commands()
        if not self._stop.is_set():
            self._flush_pending_motion()

    def _poll_loop(self) -> None:
        poll_tick = 0
        try:
            while not self._stop.is_set():
                t_start = self._clock()
                self._service_controls()
                if self.config.enable_imu and not self._stop.is_set():
                    self._poll_imu()
                    self._service_controls()
                if self.config.enable_odometry and not self._stop.is_set():
                    self._poll_odometry()
                    self._service_controls()
                if (
                    self.config.enable_luna
                    and (poll_tick % self.config.luna_poll_divider == 0)
                    and not self._stop.is_set()
                ):
                    self._poll_luna()
                    self._service_controls()
                poll_tick += 1

                elapsed = self._clock() - t_start
                sleep_s = self._period_s - elapsed
                if sleep_s > 0.0:
                    self._stop.wait(sleep_s)
        except Exception as exc:
            with self._lock:
                self._healthy = False
                self._last_error = f"{type(exc).__name__}: {exc}"
            # A failed polling thread cannot send zero. Do not leave a separate
            # UART heartbeat running and mask the lost controller from the ESP32.
            self._client.close()
        finally:
            self._fail_pending_commands("LINK_LOST")

    def _poll_imu(self) -> None:
        reply = self._client.get_imu()
        self._record_sensor("imu", reply)
        t_rx = self._clock()
        if not reply.get("accepted"):
            return
        data = reply.get("data")
        if not isinstance(data, dict):
            return

        roll_rec = data.get("roll")
        pitch_rec = data.get("pitch")
        yaw_rec = data.get("yaw")
        if not all(isinstance(r, dict) for r in (roll_rec, pitch_rec, yaw_rec)):
            return

        assert isinstance(roll_rec, dict)
        assert isinstance(pitch_rec, dict)
        assert isinstance(yaw_rec, dict)

        angles: list[float] = []
        ages: list[int] = []
        for rec in (roll_rec, pitch_rec, yaw_rec):
            val = _to_finite_float(rec.get("value_rad"))
            age = _to_nonneg_int(rec.get("age_us"))
            if (
                rec.get("quality") != "VALID"
                or val is None
                or age is None
                or age > self.config.max_esp_age_us
            ):
                with self._lock:
                    self._latest_imu = None
                return
            angles.append(val)
            ages.append(age)

        # Gyro arrives independently; only attach if also valid and fresh.
        wx = wy = wz = 0.0
        gyro_rec = data.get("gyro")
        if isinstance(gyro_rec, dict):
            gyro_age = _to_nonneg_int(gyro_rec.get("age_us"))
            xyz = gyro_rec.get("xyz_rad_s")
            if (
                gyro_rec.get("quality") == "VALID"
                and gyro_age is not None
                and gyro_age <= self.config.max_esp_age_us
                and isinstance(xyz, list)
                and len(xyz) == 3
            ):
                gx = _to_finite_float(xyz[0])
                gy = _to_finite_float(xyz[1])
                gz = _to_finite_float(xyz[2])
                if gx is not None and gy is not None and gz is not None:
                    wx, wy, wz = gx, gy, gz

        t_sample = t_rx - (max(ages) * 1e-6)
        reading = ImuReading(
            roll=angles[0],
            pitch=angles[1],
            yaw=angles[2],
            wx=wx,
            wy=wy,
            wz=wz,
            timestamp=t_sample,
        )
        epoch = _to_nonneg_int(data.get("reference_epoch"))
        with self._lock:
            self._imu_ref_epoch = epoch
            self._latest_imu = reading

    def _poll_odometry(self) -> None:
        reply = self._client.request("odometry", "get_snapshot", {})
        self._record_sensor("odom", reply)
        t_rx = self._clock()
        if not reply.get("accepted"):
            return
        data = reply.get("data")
        if isinstance(data, dict):
            self._handle_odometry_data(data, t_rx)

    def _handle_odometry_data(self, data: dict[str, Any], t_rx: float) -> None:
        quality = data.get("quality")
        pose_rec = data.get("pose")
        age_us = _to_nonneg_int(data.get("age_us"))
        sampled_at_us = _to_nonneg_int(data.get("sampled_at_us"))
        reset_epoch = _to_nonneg_int(data.get("reset_epoch"))

        if (
            quality != "VALID"
            or not isinstance(pose_rec, dict)
            or age_us is None
            or sampled_at_us is None
            or age_us > self.config.max_esp_age_us
        ):
            with self._lock:
                self._latest_odom = None
                if reset_epoch is not None:
                    self._odom_reset_epoch = reset_epoch
            return

        x = _to_finite_float(pose_rec.get("x_m"))
        y = _to_finite_float(pose_rec.get("y_m"))
        z = _to_finite_float(pose_rec.get("z_m"))
        roll = _to_finite_float(pose_rec.get("roll_rad"))
        pitch = _to_finite_float(pose_rec.get("pitch_rad"))
        yaw = _to_finite_float(pose_rec.get("yaw_rad"))
        if any(v is None for v in (x, y, z, roll, pitch, yaw)):
            with self._lock:
                self._latest_odom = None
            return

        assert x is not None and y is not None and z is not None
        assert roll is not None and pitch is not None and yaw is not None

        with self._lock:
            epoch_changed = (
                reset_epoch is not None and reset_epoch != self._odom_reset_epoch
            )
            sample_advanced = (
                self._last_odom_esp_us is None
                or sampled_at_us != self._last_odom_esp_us
            )
            if (
                not epoch_changed
                and not sample_advanced
                and self._latest_odom is not None
            ):
                # ESP32 has not produced a newer pose (e.g. frozen stance or fast poll).
                return

            t_sample = t_rx - (age_us * 1e-6)
            if (
                self._latest_odom is not None
                and t_sample <= self._latest_odom.timestamp
            ):
                t_sample = math.nextafter(self._latest_odom.timestamp, math.inf)

            self._latest_odom = OdomPose(
                x=x,
                y=y,
                z=z,
                roll=roll,
                pitch=pitch,
                yaw=yaw,
                timestamp=t_sample,
            )
            self._last_odom_esp_us = sampled_at_us
            if reset_epoch is not None:
                self._odom_reset_epoch = reset_epoch

    def _poll_luna(self) -> None:
        reply = self._client.request("luna", "get_snapshot", {})
        self._record_sensor("luna", reply)
        t_rx = self._clock()
        if not reply.get("accepted"):
            with self._lock:
                self._last_lidar_valid_ts = None
                self._latest_lidar = None
                self._lidar_inbox.clear()
            return
        data = reply.get("data")
        if not isinstance(data, dict):
            with self._lock:
                self._last_lidar_valid_ts = None
                self._latest_lidar = None
                self._lidar_inbox.clear()
            return
        age_us = _to_nonneg_int(data.get("age_us"))
        points_xy = data.get("points_xy_m")
        if (
            data.get("quality") != "VALID"
            or age_us is None
            or age_us > self.config.max_esp_age_us
            or not isinstance(points_xy, list)
        ):
            with self._lock:
                self._last_lidar_valid_ts = None
                self._latest_lidar = None
                self._lidar_inbox.clear()
            return

        t_sample = t_rx - (age_us * 1e-6)
        tag_val = float(PointTag.OBSTACLE)
        parsed_rows: list[tuple[float, float, float, float]] = []
        for item in points_xy:
            if not isinstance(item, (list, tuple)) or len(item) != 2:
                with self._lock:
                    self._last_lidar_valid_ts = None
                    self._latest_lidar = None
                    self._lidar_inbox.clear()
                return
            x = _to_finite_float(item[0])
            y = _to_finite_float(item[1])
            if x is None or y is None:
                with self._lock:
                    self._last_lidar_valid_ts = None
                    self._latest_lidar = None
                    self._lidar_inbox.clear()
                return
            parsed_rows.append((x, y, tag_val, t_sample))

        if parsed_rows:
            cloud = PointCloud(
                points=np.asarray(parsed_rows, dtype=np.float64),
                timestamp=t_sample,
            )
        else:
            cloud = PointCloud.empty(t_sample)

        with self._lock:
            self._prune_stale_lidar_inbox_locked(t_rx)
            self._last_lidar_valid_ts = t_sample
            angle = _to_finite_float(data.get("servo_angle_rad"))
            self._luna_pan = ((t_sample, angle, data.get("sweeping") is True)
                              if angle is not None else None)
            self._latest_lidar = cloud
            if parsed_rows and (t_rx - t_sample) <= self.config.max_cache_age_s:
                self._lidar_inbox.extend(parsed_rows)
