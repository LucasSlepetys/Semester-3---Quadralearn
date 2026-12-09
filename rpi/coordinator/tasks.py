from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass
from enum import Enum

try:
    from ..contracts import (
        GoalObservation,
        MotionCommand,
        NavState,
        OdomPose,
        PointCloud,
        TaskRequest,
        TeleopMotionCommand,
    )
    from ..navigation import AutonomousNavigator
    from ..point_memory.obstacle_memory import ObstacleMemory
    from ..rpi_pc_comm.rpi_teleop_receiver import RPiTeleopReceiver
except ImportError:
    from contracts import (  # pyright: ignore[reportMissingImports]
        GoalObservation,
        MotionCommand,
        NavState,
        OdomPose,
        PointCloud,
        TaskRequest,
        TeleopMotionCommand,
    )
    from navigation import AutonomousNavigator  # pyright: ignore[reportMissingImports]
    from point_memory.obstacle_memory import (  # pyright: ignore[reportMissingImports]
        ObstacleMemory,
    )
    from rpi_pc_comm.rpi_teleop_receiver import (  # pyright: ignore[reportMissingImports]
        RPiTeleopReceiver,
    )

__all__ = [
    "AutonomousSearchTask",
    "BaseTask",
    "ManualGoalConfig",
    "ManualGoalTask",
    "ManualTeleopConfig",
    "ManualTeleopTask",
    "SensorSnapshot",
    "TaskOutcome",
    "TaskStepResult",
]

_TIME_EPS_S = 1e-12


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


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

    def __init__(
        self, memory: ObstacleMemory, navigator: AutonomousNavigator
    ) -> None:
        self._memory = memory
        self._navigator = navigator

    def enter(self, request: TaskRequest, sensors: SensorSnapshot) -> None:
        del request, sensors
        self._memory.reset()
        self._navigator.reset()
        self._navigator.start()

    def step(self, sensors: SensorSnapshot) -> TaskStepResult:
        snapshot = self._memory.update(
            t_now=sensors.t_now,
            odom_pose=sensors.odom_pose,
            lidar_points=sensors.lidar_cloud,
            camera_points=sensors.camera_cloud,
        )
        cmd = self._navigator.step(
            point_cloud=snapshot,
            odom_pose=sensors.odom_pose,
            goal_observation=sensors.goal_obs,
            timestamps={"camera": sensors.goal_obs.timestamp},
            t_now=sensors.t_now,
        )
        nav_state = self._navigator.state
        if nav_state == NavState.GOAL_REACHED:
            return TaskStepResult(
                command=MotionCommand(timestamp=sensors.t_now, source="COORDINATOR"),
                outcome=TaskOutcome.COMPLETED,
                message="Goal reached",
                point_cloud=snapshot,
                nav_state=NavState.GOAL_REACHED,
            )
        if nav_state == NavState.FAULT_STOP:
            return TaskStepResult(
                command=MotionCommand(timestamp=sensors.t_now, source="COORDINATOR"),
                outcome=TaskOutcome.FAULT,
                message="Navigator fault stop",
                point_cloud=snapshot,
                nav_state=NavState.FAULT_STOP,
            )
        return TaskStepResult(
            command=cmd,
            outcome=TaskOutcome.RUNNING,
            point_cloud=snapshot,
            nav_state=nav_state,
        )

    def exit(self) -> None:
        self._navigator.stop()
        self._memory.reset()


@dataclass(frozen=True)
class ManualGoalConfig:
    """Velocity limits and completion tolerances for ManualGoalTask."""

    default_speed_m_s: float = 0.05
    default_turn_rad_s: float = 0.2618
    max_speed_m_s: float = 0.15
    max_turn_rad_s: float = 0.6
    distance_tolerance_m: float = 0.01
    angle_tolerance_rad: float = 0.03


class ManualGoalTask(BaseTask):
    """Executes a commanded distance and/or rotation goal without obstacle stops."""

    def __init__(self, config: ManualGoalConfig | None = None) -> None:
        self.config = config if config is not None else ManualGoalConfig()
        self._distance_m: float = 0.0
        self._angle_rad: float = 0.0
        self._use_odometry: bool = False
        self._speed_mag: float = self.config.default_speed_m_s
        self._turn_mag: float = self.config.default_turn_rad_s
        self._dir_fwd: float = 0.0
        self._dir_turn: float = 0.0
        self._start_t: float | None = None
        self._start_pose: OdomPose | None = None
        self._accumulated_yaw: float = 0.0
        self._prev_yaw: float | None = None

    def enter(self, request: TaskRequest, sensors: SensorSnapshot) -> None:
        self._distance_m = request.distance_m
        self._angle_rad = request.angle_rad
        self._use_odometry = request.use_odometry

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

    def step(self, sensors: SensorSnapshot) -> TaskStepResult:
        if self._distance_m == 0.0 and self._angle_rad == 0.0:
            return TaskStepResult(
                command=MotionCommand(timestamp=sensors.t_now, source="MANUAL"),
                outcome=TaskOutcome.COMPLETED,
                message="Manual goal completed",
            )

        if not self._use_odometry:
            return self._step_open_loop(sensors)
        return self._step_closed_loop(sensors)

    def _step_open_loop(self, sensors: SensorSnapshot) -> TaskStepResult:
        start_t = self._start_t if self._start_t is not None else sensors.t_now
        dt = max(0.0, sensors.t_now - start_t)

        dist_dur = (
            abs(self._distance_m) / self._speed_mag if self._distance_m != 0.0 else 0.0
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

        traveled_m = math.hypot(
            pose.x - self._start_pose.x, pose.y - self._start_pose.y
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
        self._use_odometry = False
        self._dir_fwd = 0.0
        self._dir_turn = 0.0
        self._start_t = None
        self._start_pose = None
        self._accumulated_yaw = 0.0
        self._prev_yaw = None


@dataclass(frozen=True)
class ManualTeleopConfig:
    """Velocity, posture rate/limit, and dead-man timeout parameters for teleop."""

    max_forward_m_s: float = 0.08
    max_lateral_m_s: float = 0.05
    max_turn_rad_s: float = 0.35
    pitch_rate_rad_s: float = 0.25
    max_pitch_rad: float = 0.20
    roll_rate_rad_s: float = 0.25
    max_roll_rad: float = 0.20
    height_rate_m_s: float = 0.04
    max_height_offset_m: float = 0.03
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
        self._roll_rad: float = 0.0
        self._pitch_rad: float = 0.0
        self._height_offset_m: float = 0.0
        self._last_rx_t: float | None = None
        self._last_step_t: float = 0.0

    def enter(self, request: TaskRequest, sensors: SensorSnapshot) -> None:
        del request
        self._last_keys = frozenset()
        self._roll_rad = 0.0
        self._pitch_rad = 0.0
        self._height_offset_m = 0.0
        self._last_rx_t = None
        self._last_step_t = sensors.t_now
        self._receiver.start()

    def step(self, sensors: SensorSnapshot) -> TaskStepResult:
        dt = max(0.0, sensors.t_now - self._last_step_t)
        self._last_step_t = sensors.t_now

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
        lat = (int("q" in keys) - int("e" in keys)) * self.config.max_lateral_m_s
        turn = (int("a" in keys) - int("d" in keys)) * self.config.max_turn_rad_s

        if "c" in keys:
            self._roll_rad = 0.0
            self._pitch_rad = 0.0
            self._height_offset_m = 0.0
        else:
            pitch_delta = (
                (int("i" in keys) - int("k" in keys))
                * self.config.pitch_rate_rad_s
                * dt
            )
            roll_delta = (
                (int("j" in keys) - int("l" in keys))
                * self.config.roll_rate_rad_s
                * dt
            )
            height_delta = (
                (int("r" in keys) - int("f" in keys))
                * self.config.height_rate_m_s
                * dt
            )
            self._pitch_rad = _clamp(
                self._pitch_rad + pitch_delta, self.config.max_pitch_rad
            )
            self._roll_rad = _clamp(
                self._roll_rad + roll_delta, self.config.max_roll_rad
            )
            self._height_offset_m = _clamp(
                self._height_offset_m + height_delta, self.config.max_height_offset_m
            )

        cmd = TeleopMotionCommand(
            forward_m_s=fwd,
            turn_rad_s=turn,
            lateral_m_s=lat,
            roll_rad=self._roll_rad,
            pitch_rad=self._pitch_rad,
            height_offset_m=self._height_offset_m,
            timestamp=sensors.t_now,
            source="MANUAL",
        )
        return TaskStepResult(command=cmd, outcome=TaskOutcome.RUNNING)

    def exit(self) -> None:
        self._receiver.close()
        self._last_keys = frozenset()
        self._roll_rad = 0.0
        self._pitch_rad = 0.0
        self._height_offset_m = 0.0
        self._last_rx_t = None
