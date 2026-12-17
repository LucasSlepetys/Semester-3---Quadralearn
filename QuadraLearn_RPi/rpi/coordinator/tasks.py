from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass
from enum import Enum
from typing import Any

try:
    from ..contracts import (
        GoalObservation,
        MotionCommand,
        NavState,
        OdomPose,
        PointCloud,
        SystemState,
        TaskRequest,
    )
    from ..navigation import AutonomousNavigator
    from ..pc_comm.teleop_receiver import RPiTeleopReceiver
    from ..point_memory.point_cloud_memory import ObstacleMemory
except ImportError:
    from rpi.contracts import (  # pyright: ignore[reportMissingImports]
        GoalObservation,
        MotionCommand,
        NavState,
        OdomPose,
        PointCloud,
        SystemState,
        TaskRequest,
    )
    from rpi.navigation import (  # pyright: ignore[reportMissingImports]
        AutonomousNavigator,
    )
    from rpi.pc_comm.teleop_receiver import (  # pyright: ignore[reportMissingImports]
        RPiTeleopReceiver,
    )
    from rpi.point_memory.point_cloud_memory import (  # pyright: ignore[reportMissingImports]
        ObstacleMemory,
    )

__all__ = [
    "AutonomousSearchTask",
    "BaseTask",
    "ManualGoalConfig",
    "ManualGoalTask",
    "ManualTeleopConfig",
    "ManualTeleopTask",
    "SensorSnapshot",
    "SequenceTask",
    "TaskOutcome",
    "TaskStepResult",
    "build_routine_steps",
]

_TIME_EPS_S = 1e-12


class TaskOutcome(Enum):
    """Lifecycle outcome reported by a task on each tick."""

    RUNNING = "RUNNING"
    COMPLETED = "COMPLETED"
    FAULT = "FAULT"


@dataclass(frozen=True)
class SensorSnapshot:
    """Single-tick bundle of sensor inputs passed into the coordinator and tasks."""

    t_now: float
    camera_cloud: PointCloud
    goal_obs: GoalObservation
    lidar_cloud: PointCloud | None = None
    odom_pose: OdomPose | None = None
    map_cloud: PointCloud | None = None
    remembered_goal: GoalObservation | None = None
    sensor_issue: str = ""
    system_fault: str = ""


@dataclass(frozen=True)
class TaskStepResult:
    """Single-tick output produced by a BaseTask implementation."""

    command: MotionCommand
    outcome: TaskOutcome = TaskOutcome.RUNNING
    message: str = ""
    point_cloud: PointCloud | None = None
    nav_state: NavState | None = None


class BaseTask(ABC):
    """Uniform single-threaded lifecycle interface for coordinator-managed tasks."""

    @abstractmethod
    def enter(self, request: TaskRequest, sensors: SensorSnapshot) -> None:
        """Initialize or reset internal state when the task becomes active."""

    @abstractmethod
    def step(self, sensors: SensorSnapshot) -> TaskStepResult:
        """Advance the task by one tick and return its command and outcome."""

    @abstractmethod
    def exit(self) -> None:
        """Cleanly tear down and reset task state on stop, completion, or fault."""


class AutonomousSearchTask(BaseTask):
    """Wraps ObstacleMemory and AutonomousNavigator for autonomous search."""

    def __init__(self, memory: ObstacleMemory, navigator: AutonomousNavigator,
                 sensor_grace_s: float = 2.5) -> None:
        self._memory = memory
        self._navigator = navigator
        self._sensor_grace_s = sensor_grace_s
        self._waiting_since: float | None = None
        self._shared_map = False

    @property
    def arena(self) -> dict | None:
        return self._navigator.arena

    @property
    def phase(self) -> str:
        return "WAITING FOR SENSORS" if self._waiting_since is not None else self._navigator.get_debug_state()["motion_phase"]

    def enter(self, request: TaskRequest, sensors: SensorSnapshot) -> None:
        self._waiting_since = None
        self._shared_map = sensors.map_cloud is not None
        if not self._shared_map:
            self._memory.reset()
        self._navigator.reset()
        self._navigator.start()

    def step(self, sensors: SensorSnapshot) -> TaskStepResult:
        snapshot = sensors.map_cloud if sensors.map_cloud is not None else self._memory.update(
            t_now=sensors.t_now,
            odom_pose=sensors.odom_pose,
            lidar_points=sensors.lidar_cloud,
            camera_points=sensors.camera_cloud,
        )
        if sensors.sensor_issue:
            if self._waiting_since is None:
                self._waiting_since = sensors.t_now
                self._navigator.rescan()
            expired = sensors.t_now - self._waiting_since >= self._sensor_grace_s
            # Missing floor contact or a late frame can recover without a new
            # start position. Explicit hardware faults still go to the coordinator.
            if (getattr(self._navigator, "arena_enabled", False) and
                    sensors.sensor_issue in ("floor odometry", "fresh IMU data",
                                             "fresh camera frames", "Stale camera frames")):
                expired = False
            return TaskStepResult(
                command=MotionCommand(timestamp=sensors.t_now, source="COORDINATOR"),
                outcome=TaskOutcome.FAULT if expired else TaskOutcome.RUNNING,
                message=("Sensor timeout. " if expired else "Waiting for ") + sensors.sensor_issue,
                point_cloud=snapshot,
                nav_state=NavState.FAULT_STOP if expired else self._navigator.state,
            )
        self._waiting_since = None
        cmd = self._navigator.step(
            point_cloud=snapshot,
            odom_pose=sensors.odom_pose,
            goal_observation=sensors.goal_obs,
            timestamps={"camera": sensors.goal_obs.timestamp},
            t_now=sensors.t_now,
        )
        nav_state = self._navigator.state
        if nav_state == NavState.GOAL_BLOCKED:
            dbg = self._navigator.get_debug_state()
            front = dbg["min_front_dist_m"]
            detail = (f"Nearest point ahead {front:.2f} m from body centre."
                      if front is not None else dbg["reason"])
            return TaskStepResult(
                command=MotionCommand(timestamp=sensors.t_now, source="COORDINATOR"),
                outcome=TaskOutcome.COMPLETED,
                message=f"Goal blocked by obstacle or red boundary. Stopped. {detail}",
                point_cloud=snapshot, nav_state=nav_state,
            )
        if nav_state == NavState.GOAL_REACHED:
            return TaskStepResult(
                command=MotionCommand(timestamp=sensors.t_now, source="COORDINATOR"),
                outcome=TaskOutcome.COMPLETED,
                message="Goal reached",
                point_cloud=snapshot,
                nav_state=NavState.GOAL_REACHED,
            )
        if nav_state == NavState.FAULT_STOP:
            reason = self._navigator.get_debug_state().get("fault_reason")
            msg = (
                f"Navigator fault stop: {reason}"
                if reason
                else "Navigator fault stop"
            )
            return TaskStepResult(
                command=MotionCommand(timestamp=sensors.t_now, source="COORDINATOR"),
                outcome=TaskOutcome.FAULT,
                message=msg,
                point_cloud=snapshot,
                nav_state=NavState.FAULT_STOP,
            )
        return TaskStepResult(
            command=cmd,
            outcome=TaskOutcome.RUNNING,
            message=self._navigator.get_debug_state().get("reason", ""),
            point_cloud=snapshot,
            nav_state=nav_state,
        )

    def exit(self) -> None:
        self._navigator.stop()
        if not self._shared_map:
            self._memory.reset()


@dataclass(frozen=True)
class ManualGoalConfig:
    """Velocity limits and completion tolerances for ManualGoalTask."""

    default_speed_m_s: float = 0.015
    default_turn_rad_s: float = 0.060
    max_speed_m_s: float = 0.016
    max_turn_rad_s: float = 0.065
    distance_tolerance_m: float = 0.01
    angle_tolerance_rad: float = 0.03
    enable_yaw_compensation: bool = True
    yaw_kp: float = 0.5
    max_yaw_correction_rad_s: float = 0.045
    prefer_odom_yaw: bool = True
    open_loop_distance_scale: float = 1.0  # Stage 6 empirical ~1.25
    odom_distance_scale: float = 1.0  # Stage 6 empirical ~1.39


class ManualGoalTask(BaseTask):
    """Executes a commanded distance, turn, or timed goal without obstacle stops."""

    def __init__(self, config: ManualGoalConfig | None = None) -> None:
        self.config = config if config is not None else ManualGoalConfig()
        self._distance_m: float = 0.0
        self._angle_rad: float = 0.0
        self._duration_s: float | None = None
        self._use_odometry: bool = False
        self._use_odom_yaw: bool | None = None
        self._yaw_closed_loop: bool = False
        self._yaw_required: bool = False
        self._speed_mag: float = self.config.default_speed_m_s
        self._turn_mag: float = self.config.default_turn_rad_s
        self._dir_fwd: float = 0.0
        self._dir_turn: float = 0.0
        self._start_t: float | None = None
        self._start_pose: OdomPose | None = None
        self._hold_yaw: float | None = None
        self._accumulated_yaw: float = 0.0
        self._prev_yaw: float | None = None

    def enter(self, request: TaskRequest, sensors: SensorSnapshot) -> None:
        self._distance_m = request.distance_m
        self._angle_rad = request.angle_rad
        self._duration_s = request.duration_s
        self._use_odometry = request.use_odometry
        self._use_odom_yaw = request.use_odom_yaw

        raw_speed = (
            request.speed_m_s
            if request.speed_m_s is not None
            else self.config.default_speed_m_s
        )
        raw_turn = (
            request.turn_rad_s
            if request.turn_rad_s is not None
            else self.config.default_turn_rad_s
        )
        self._speed_mag = min(raw_speed, self.config.max_speed_m_s)
        self._turn_mag = min(raw_turn, self.config.max_turn_rad_s)

        if (
            self._duration_s is not None
            and self._distance_m == 0.0
            and self._angle_rad == 0.0
        ):
            self._dir_fwd = 1.0
            self._dir_turn = 0.0
        else:
            self._dir_fwd = (
                0.0 if self._distance_m == 0.0 else math.copysign(1.0, self._distance_m)
            )
            self._dir_turn = (
                0.0 if self._angle_rad == 0.0 else math.copysign(1.0, self._angle_rad)
            )

        self._start_t = sensors.t_now
        self._start_pose = sensors.odom_pose
        self._accumulated_yaw = 0.0
        self._prev_yaw = (
            sensors.odom_pose.yaw if sensors.odom_pose is not None else None
        )
        self._hold_yaw = (
            sensors.odom_pose.yaw
            if (
                sensors.odom_pose is not None
                and self._angle_rad == 0.0
                and self.config.enable_yaw_compensation
                and self._use_odom_yaw is not False
            )
            else None
        )

        is_pure_turn = (
            self._angle_rad != 0.0
            and self._distance_m == 0.0
            and self._duration_s is None
        )
        if is_pure_turn and (self._use_odometry or self._use_odom_yaw is True):
            self._yaw_closed_loop = True
            self._yaw_required = True
        elif (
            is_pure_turn
            and self._use_odom_yaw is None
            and self.config.prefer_odom_yaw
            and sensors.odom_pose is not None
        ):
            self._yaw_closed_loop = True
            self._yaw_required = False
        else:
            self._yaw_closed_loop = False
            self._yaw_required = False

    def _compute_straight_yaw_cmd(self, pose: OdomPose | None) -> float:
        if (
            self._angle_rad != 0.0
            or not self.config.enable_yaw_compensation
            or self._use_odom_yaw is False
            or pose is None
        ):
            return 0.0
        if self._hold_yaw is None:
            self._hold_yaw = pose.yaw
        diff = self._hold_yaw - pose.yaw
        err = math.atan2(math.sin(diff), math.cos(diff))
        limit = min(self.config.max_yaw_correction_rad_s, self.config.max_turn_rad_s)
        return max(-limit, min(limit, self.config.yaw_kp * err))

    def step(self, sensors: SensorSnapshot) -> TaskStepResult:
        if (
            self._duration_s is None
            and self._distance_m == 0.0
            and self._angle_rad == 0.0
        ):
            return TaskStepResult(
                command=MotionCommand(timestamp=sensors.t_now, source="MANUAL"),
                outcome=TaskOutcome.COMPLETED,
                message="Manual goal completed",
            )

        if self._duration_s is not None:
            return self._step_timed(sensors)

        is_pure_turn = self._angle_rad != 0.0 and self._distance_m == 0.0
        if is_pure_turn:
            if (
                not self._yaw_closed_loop
                and self._use_odom_yaw is None
                and self.config.prefer_odom_yaw
                and sensors.odom_pose is not None
            ):
                self._yaw_closed_loop = True
                self._prev_yaw = sensors.odom_pose.yaw
            if self._yaw_closed_loop:
                return self._step_closed_loop_turn(sensors)
            return self._step_open_loop(sensors)

        if not self._use_odometry:
            return self._step_open_loop(sensors)
        return self._step_closed_loop(sensors)

    def _step_timed(self, sensors: SensorSnapshot) -> TaskStepResult:
        assert self._duration_s is not None
        start_t = self._start_t if self._start_t is not None else sensors.t_now
        dt = max(0.0, sensors.t_now - start_t)
        if dt >= (self._duration_s - _TIME_EPS_S):
            return TaskStepResult(
                command=MotionCommand(timestamp=sensors.t_now, source="MANUAL"),
                outcome=TaskOutcome.COMPLETED,
                message="Manual goal completed",
            )

        fwd_cmd = self._dir_fwd * self._speed_mag
        turn_cmd = (
            self._compute_straight_yaw_cmd(sensors.odom_pose)
            if self._angle_rad == 0.0
            else self._dir_turn * self._turn_mag
        )
        return TaskStepResult(
            command=MotionCommand(
                forward_m_s=fwd_cmd,
                turn_rad_s=turn_cmd,
                timestamp=sensors.t_now,
                source="MANUAL",
            ),
            outcome=TaskOutcome.RUNNING,
        )

    def _step_closed_loop_turn(self, sensors: SensorSnapshot) -> TaskStepResult:
        pose = sensors.odom_pose
        if pose is None:
            if self._yaw_required:
                return TaskStepResult(
                    command=MotionCommand(timestamp=sensors.t_now, source="MANUAL"),
                    outcome=TaskOutcome.FAULT,
                    message="Odometry unavailable for closed-loop yaw turn",
                )
            return self._step_open_loop(sensors)

        if self._prev_yaw is not None:
            dyaw = pose.yaw - self._prev_yaw
            self._accumulated_yaw += math.atan2(math.sin(dyaw), math.cos(dyaw))
        self._prev_yaw = pose.yaw

        yaw_progress = self._accumulated_yaw * self._dir_turn
        if yaw_progress >= max(0.0, abs(self._angle_rad) - self.config.angle_tolerance_rad):
            return TaskStepResult(
                command=MotionCommand(timestamp=sensors.t_now, source="MANUAL"),
                outcome=TaskOutcome.COMPLETED,
                message="Manual goal completed",
            )
        return TaskStepResult(
            command=MotionCommand(
                forward_m_s=0.0,
                turn_rad_s=self._dir_turn * self._turn_mag,
                timestamp=sensors.t_now,
                source="MANUAL",
            ),
            outcome=TaskOutcome.RUNNING,
        )

    def _step_open_loop(self, sensors: SensorSnapshot) -> TaskStepResult:
        start_t = self._start_t if self._start_t is not None else sensors.t_now
        dt = max(0.0, sensors.t_now - start_t)

        dist_dur = (
            abs(self._distance_m) * self.config.open_loop_distance_scale / self._speed_mag
            if self._distance_m != 0.0
            else 0.0
        )
        turn_dur = (
            abs(self._angle_rad) / self._turn_mag if self._angle_rad != 0.0 else 0.0
        )

        dist_done = self._distance_m == 0.0 or dt >= (dist_dur - _TIME_EPS_S)
        turn_done = self._angle_rad == 0.0 or dt >= (turn_dur - _TIME_EPS_S)

        if dist_done and turn_done:
            return TaskStepResult(
                command=MotionCommand(timestamp=sensors.t_now, source="MANUAL"),
                outcome=TaskOutcome.COMPLETED,
                message="Manual goal completed",
            )

        fwd_cmd = 0.0 if dist_done else self._dir_fwd * self._speed_mag
        if not dist_done and self._angle_rad == 0.0:
            turn_cmd = self._compute_straight_yaw_cmd(sensors.odom_pose)
        else:
            turn_cmd = 0.0 if turn_done else self._dir_turn * self._turn_mag
        return TaskStepResult(
            command=MotionCommand(
                forward_m_s=fwd_cmd,
                turn_rad_s=turn_cmd,
                timestamp=sensors.t_now,
                source="MANUAL",
            ),
            outcome=TaskOutcome.RUNNING,
        )

    def _step_closed_loop(self, sensors: SensorSnapshot) -> TaskStepResult:
        pose = sensors.odom_pose
        if pose is None or self._start_pose is None:
            return TaskStepResult(
                command=MotionCommand(timestamp=sensors.t_now, source="MANUAL"),
                outcome=TaskOutcome.FAULT,
                message="Odometry unavailable for closed-loop manual goal",
            )

        traveled_m = (
            math.hypot(pose.x - self._start_pose.x, pose.y - self._start_pose.y)
            * self.config.odom_distance_scale
        )
        if self._prev_yaw is not None:
            dyaw = pose.yaw - self._prev_yaw
            self._accumulated_yaw += math.atan2(math.sin(dyaw), math.cos(dyaw))
        self._prev_yaw = pose.yaw

        dist_target = abs(self._distance_m)
        dist_done = dist_target == 0.0 or traveled_m >= max(
            0.0, dist_target - self.config.distance_tolerance_m
        )

        angle_target = abs(self._angle_rad)
        yaw_progress = self._accumulated_yaw * self._dir_turn
        turn_done = angle_target == 0.0 or yaw_progress >= max(
            0.0, angle_target - self.config.angle_tolerance_rad
        )

        if dist_done and turn_done:
            return TaskStepResult(
                command=MotionCommand(timestamp=sensors.t_now, source="MANUAL"),
                outcome=TaskOutcome.COMPLETED,
                message="Manual goal completed",
            )

        fwd_cmd = 0.0 if dist_done else self._dir_fwd * self._speed_mag
        if not dist_done and self._angle_rad == 0.0:
            turn_cmd = self._compute_straight_yaw_cmd(pose)
        else:
            turn_cmd = 0.0 if turn_done else self._dir_turn * self._turn_mag
        return TaskStepResult(
            command=MotionCommand(
                forward_m_s=fwd_cmd,
                turn_rad_s=turn_cmd,
                timestamp=sensors.t_now,
                source="MANUAL",
            ),
            outcome=TaskOutcome.RUNNING,
        )

    def exit(self) -> None:
        self._distance_m = 0.0
        self._angle_rad = 0.0
        self._duration_s = None
        self._use_odometry = False
        self._use_odom_yaw = None
        self._yaw_closed_loop = False
        self._yaw_required = False
        self._dir_fwd = 0.0
        self._dir_turn = 0.0
        self._start_t = None
        self._start_pose = None
        self._hold_yaw = None
        self._accumulated_yaw = 0.0
        self._prev_yaw = None


@dataclass(frozen=True)
class ManualTeleopConfig:
    """Velocity limits and dead-man timeout parameters for 2-DOF teleop."""

    max_forward_m_s: float = 0.015
    max_turn_rad_s: float = 0.060
    deadman_timeout_s: float = 0.40


class ManualTeleopTask(BaseTask):
    """Non-blocking PC-driven keyboard teleoperation task using UDP port 5006."""

    def __init__(
        self,
        receiver: RPiTeleopReceiver,
        config: ManualTeleopConfig | None = None,
    ) -> None:
        self._receiver = receiver
        self.config = config if config is not None else ManualTeleopConfig()
        self._last_keys: frozenset[str] = frozenset()
        self._last_rx_t: float | None = None

    def enter(self, request: TaskRequest, sensors: SensorSnapshot) -> None:
        del request, sensors
        self._last_keys = frozenset()
        self._last_rx_t = None
        self._receiver.start()

    def step(self, sensors: SensorSnapshot) -> TaskStepResult:
        packet_keys = self._receiver.receive_latest()
        if packet_keys is not None:
            self._last_keys = packet_keys
            self._last_rx_t = sensors.t_now

        if (
            self._last_rx_t is None
            or (sensors.t_now - self._last_rx_t) > self.config.deadman_timeout_s
        ):
            keys: frozenset[str] = frozenset()
        else:
            keys = self._last_keys

        fwd = (int("w" in keys) - int("s" in keys)) * self.config.max_forward_m_s
        turn = (int("a" in keys) - int("d" in keys)) * self.config.max_turn_rad_s

        cmd = MotionCommand(
            forward_m_s=fwd,
            turn_rad_s=turn,
            timestamp=sensors.t_now,
            source="MANUAL",
        )
        return TaskStepResult(command=cmd, outcome=TaskOutcome.RUNNING)

    def exit(self) -> None:
        self._receiver.close()
        self._last_keys = frozenset()
        self._last_rx_t = None


def build_routine_steps(
    name: str,
    *,
    stand_s: float | None = None,
    cycles: int | None = None,
    duration_s: float | None = None,
) -> tuple[dict[str, Any], ...]:
    """Build predefined step tuples for routines r1, r2, and r7."""
    key = name.strip().lower()
    if key == "r1":
        dur = 300.0 if stand_s is None else float(stand_s)
        if not math.isfinite(dur) or dur <= 0.0:
            raise ValueError(f"stand_s must be finite and > 0, got {stand_s!r}")
        return ({"type": "stand", "duration_s": dur}, {"type": "manual_goal", "distance_m": 1.0}, {"type": "manual_goal", "distance_m": -1.0})
    if key == "r2":
        dur = 105.0 if duration_s is None else float(duration_s)
        if not math.isfinite(dur) or dur <= 0.0:
            raise ValueError(f"duration_s must be finite and > 0, got {duration_s!r}")
        return ({"type": "manual_goal", "distance_m": 1.0, "angle_rad": 1.0, "duration_s": dur, "speed_m_s": 0.015, "turn_rad_s": 0.060},)
    if key == "r7":
        count = 1 if cycles is None else cycles
        if isinstance(count, bool) or not isinstance(count, int) or count < 1:
            raise ValueError(f"cycles must be an int >= 1, got {cycles!r}")
        pair = ({"type": "manual_goal", "distance_m": 0.5}, {"type": "manual_goal", "distance_m": -0.5})
        return tuple(dict(s) for _ in range(count) for s in pair)
    raise ValueError(f"Unknown routine {name!r}; expected r1, r2, or r7")


class SequenceTask(BaseTask):
    """Executes sequential stand and manual_goal steps with repeat/duration limits."""

    def __init__(self, manual_goal_config: ManualGoalConfig | None = None) -> None:
        self._goal_task = ManualGoalTask(config=manual_goal_config)
        self.exit()

    def set_goal_config(self, config: ManualGoalConfig) -> None:
        self._goal_task.config = config

    def enter(self, request: TaskRequest, sensors: SensorSnapshot) -> None:
        self.exit()
        self._steps = request.sequence_steps or ()
        self._repeat, self._max_duration_s, self._seq_start_t = request.sequence_repeat, request.sequence_max_duration_s, sensors.t_now

    def _begin_step(self, sensors: SensorSnapshot) -> str | None:
        step = self._steps[self._step_idx]
        kind = step.get("type")
        if kind == "stand":
            raw = step.get("duration_s")
            if isinstance(raw, bool) or not isinstance(raw, (int, float)) or not math.isfinite(raw) or raw < 0.0:
                return f"Invalid stand duration_s: {raw!r}"
            self._active_type, self._step_start_t, self._stand_dur_s = "stand", sensors.t_now, float(raw)
            return None
        if kind == "manual_goal":
            try:
                sub = TaskRequest.start(
                    SystemState.MANUAL_GOAL,
                    distance_m=step.get("distance_m", 0.0), angle_rad=step.get("angle_rad", 0.0),
                    speed_m_s=step.get("speed_m_s"), turn_rad_s=step.get("turn_rad_s"),
                    use_odometry=step.get("use_odometry", False), timestamp=sensors.t_now,
                    duration_s=step.get("duration_s"), use_odom_yaw=step.get("use_odom_yaw"),
                )
            except (TypeError, ValueError) as exc:
                return f"Invalid manual_goal step: {exc}"
            self._goal_task.enter(sub, sensors)
            self._active_type = "manual_goal"
            return None
        return f"Unsupported sequence step type: {kind!r}"

    def _advance(self) -> bool:
        self._active_type = None
        self._step_idx += 1
        if self._step_idx >= len(self._steps):
            self._step_idx, self._cycle = 0, self._cycle + 1
        return self._cycle >= self._repeat

    def step(self, sensors: SensorSnapshot) -> TaskStepResult:
        zero = MotionCommand(timestamp=sensors.t_now, source="SEQUENCE")
        if self._max_duration_s is not None and self._seq_start_t is not None and (sensors.t_now - self._seq_start_t) >= (self._max_duration_s - _TIME_EPS_S):
            return TaskStepResult(command=zero, outcome=TaskOutcome.COMPLETED, message="Sequence max duration reached")
        if not self._steps or self._cycle >= self._repeat:
            return TaskStepResult(command=zero, outcome=TaskOutcome.COMPLETED, message="Sequence completed")
        for _ in range(len(self._steps) + 1):
            if self._active_type is None and (err := self._begin_step(sensors)) is not None:
                return TaskStepResult(command=zero, outcome=TaskOutcome.FAULT, message=err)
            msg = f"Sequence {self._cycle + 1}/{self._repeat} step {self._step_idx + 1}/{len(self._steps)}: {self._active_type}"
            if self._active_type == "stand":
                if (sensors.t_now - self._step_start_t) < (self._stand_dur_s - _TIME_EPS_S):
                    return TaskStepResult(command=zero, outcome=TaskOutcome.RUNNING, message=msg)
            else:
                res = self._goal_task.step(sensors)
                if res.outcome != TaskOutcome.COMPLETED:
                    return res if res.outcome == TaskOutcome.FAULT else TaskStepResult(command=res.command, outcome=TaskOutcome.RUNNING, message=msg)
                self._goal_task.exit()
            if self._advance():
                return TaskStepResult(command=zero, outcome=TaskOutcome.COMPLETED, message="Sequence completed")
        return TaskStepResult(command=zero, outcome=TaskOutcome.RUNNING, message="Sequence stepping")

    def exit(self) -> None:
        self._goal_task.exit()
        self._steps: tuple[dict[str, Any], ...] = ()
        self._repeat, self._cycle, self._step_idx = 1, 0, 0
        self._max_duration_s: float | None = None
        self._seq_start_t: float | None = None
        self._active_type: str | None = None
        self._step_start_t, self._stand_dur_s = 0.0, 0.0
