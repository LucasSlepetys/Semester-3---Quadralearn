from __future__ import annotations

from collections.abc import Callable, Mapping

import numpy as np

try:
    from ..contracts import (
        MotionCommand,
        PointCloud,
        SystemEvent,
        SystemState,
        SystemStatus,
        TaskAction,
        TaskRequest,
        TelemetryPacket,
    )
    from ..pc_comm.telemetry_sender import RPiWifiSender
except ImportError:
    from rpi.contracts import (  # pyright: ignore[reportMissingImports]
        MotionCommand,
        PointCloud,
        SystemEvent,
        SystemState,
        SystemStatus,
        TaskAction,
        TaskRequest,
        TelemetryPacket,
    )
    from rpi.pc_comm.telemetry_sender import (  # pyright: ignore[reportMissingImports]
        RPiWifiSender,
    )

try:
    from .tasks import BaseTask, SensorSnapshot, TaskOutcome
except ImportError:
    from rpi.coordinator.tasks import (  # pyright: ignore[reportMissingImports]
        BaseTask,
        SensorSnapshot,
        TaskOutcome,
    )

__all__ = ["SystemCoordinator"]


class SystemCoordinator:
    """Top-level deterministic FSM orchestrator and sole MotionCommand dispatcher."""

    def __init__(
        self,
        tasks: Mapping[SystemState, BaseTask],
        telemetry_sender: RPiWifiSender | None = None,
        locomotion_sink: Callable[[MotionCommand], None] | None = None,
    ) -> None:
        self._tasks: dict[SystemState, BaseTask] = dict(tasks)
        self._telemetry_sender = telemetry_sender
        self._locomotion_sink = locomotion_sink
        self._state: SystemState = SystemState.IDLE
        self._fault_message: str = ""
        self._status: SystemStatus = SystemStatus(
            state=SystemState.IDLE,
            event=SystemEvent.IDLE,
            message="System idle",
            nav_state=None,
            timestamp=0.0,
        )

    @property
    def state(self) -> SystemState:
        """Current top-level FSM state."""
        return self._state

    @property
    def status(self) -> SystemStatus:
        """Latest emitted SystemStatus snapshot."""
        return self._status

    @staticmethod
    def _zero_command(t_now: float) -> MotionCommand:
        return MotionCommand(timestamp=t_now, source="COORDINATOR")

    def _stop_active_task(self) -> bool:
        if self._state in self._tasks:
            self._tasks[self._state].exit()
            return True
        return False

    @staticmethod
    def _combine_sensor_clouds(sensors: SensorSnapshot) -> PointCloud:
        if sensors.map_cloud is not None:
            return sensors.map_cloud
        lidar = sensors.lidar_cloud
        camera = sensors.camera_cloud
        if lidar is None or len(lidar) == 0:
            return camera
        if len(camera) == 0:
            return lidar
        merged = np.vstack((lidar.points, camera.points))
        return PointCloud(
            points=merged,
            timestamp=max(lidar.timestamp, camera.timestamp),
        )

    def _dispatch(
        self,
        cmd: MotionCommand,
        sensors: SensorSnapshot,
        step_point_cloud: PointCloud | None,
    ) -> tuple[MotionCommand, SystemStatus]:
        if self._locomotion_sink is not None:
            self._locomotion_sink(cmd)

        if self._telemetry_sender is not None:
            cloud = (
                step_point_cloud
                if step_point_cloud is not None
                else self._combine_sensor_clouds(sensors)
            )
            self._telemetry_sender.send(
                TelemetryPacket(
                    point_cloud=cloud,
                    motion_command=cmd,
                    nav_state=self._status.nav_state,
                    goal=sensors.goal_obs,
                    remembered_goal=sensors.remembered_goal,
                    phase=getattr(self._tasks.get(self._state), "phase", None),
                    arena=getattr(self._tasks.get(self._state), "arena", None),
                )
            )

        return cmd, self._status

    def step(
        self,
        sensors: SensorSnapshot,
        pending_request: TaskRequest | None = None,
    ) -> tuple[MotionCommand, SystemStatus]:
        """Process an optional TaskRequest, step any active task, and dispatch outputs."""
        t_now = sensors.t_now
        rejected_msg: str | None = None

        if pending_request is not None:
            if pending_request.action == TaskAction.STOP:
                if self._stop_active_task():
                    self._state = SystemState.IDLE
                    self._fault_message = ""
                    self._status = SystemStatus(
                        state=SystemState.IDLE,
                        event=SystemEvent.STOPPED,
                        message="Task stopped",
                        nav_state=None,
                        timestamp=t_now,
                    )
                elif self._state == SystemState.FAULT_STOP:
                    self._state = SystemState.IDLE
                    self._fault_message = ""
                    self._status = SystemStatus(
                        state=SystemState.IDLE,
                        event=SystemEvent.IDLE,
                        message="Fault cleared",
                        nav_state=None,
                        timestamp=t_now,
                    )
                else:
                    self._status = SystemStatus(
                        state=SystemState.IDLE,
                        event=SystemEvent.IDLE,
                        message="System idle",
                        nav_state=None,
                        timestamp=t_now,
                    )
                return self._dispatch(self._zero_command(t_now), sensors, None)

            if pending_request.action == TaskAction.START:
                if self._state == SystemState.IDLE:
                    target = pending_request.target_state
                    if target is None or target not in self._tasks:
                        self._status = SystemStatus(
                            state=SystemState.IDLE,
                            event=SystemEvent.REJECTED,
                            message=f"Unregistered task state: {target}",
                            nav_state=None,
                            timestamp=t_now,
                        )
                        return self._dispatch(self._zero_command(t_now), sensors, None)
                    self._tasks[target].enter(pending_request, sensors)
                    self._state = target
                elif self._state == SystemState.FAULT_STOP:
                    self._status = SystemStatus(
                        state=SystemState.FAULT_STOP,
                        event=SystemEvent.REJECTED,
                        message="Busy in FAULT_STOP; send STOP first",
                        nav_state=None,
                        timestamp=t_now,
                    )
                    return self._dispatch(self._zero_command(t_now), sensors, None)
                else:
                    rejected_msg = f"Busy in {self._state.value}; send STOP first"

        if self._state == SystemState.IDLE:
            self._status = SystemStatus(
                state=SystemState.IDLE,
                event=SystemEvent.IDLE,
                message="System idle",
                nav_state=None,
                timestamp=t_now,
            )
            return self._dispatch(self._zero_command(t_now), sensors, None)

        if self._state == SystemState.FAULT_STOP:
            self._status = SystemStatus(
                state=SystemState.FAULT_STOP,
                event=SystemEvent.FAULT,
                message=self._fault_message or "System in fault stop",
                nav_state=None,
                timestamp=t_now,
            )
            return self._dispatch(self._zero_command(t_now), sensors, None)

        active_task = self._tasks[self._state]
        if sensors.system_fault:
            active_task.exit()
            self._state = SystemState.FAULT_STOP
            self._fault_message = sensors.system_fault
            self._status = SystemStatus(state=self._state, event=SystemEvent.FAULT,
                                        message=self._fault_message, timestamp=t_now)
            return self._dispatch(self._zero_command(t_now), sensors, None)
        result = active_task.step(sensors)

        if result.outcome == TaskOutcome.COMPLETED:
            active_task.exit()
            self._state = SystemState.IDLE
            self._fault_message = ""
            self._status = SystemStatus(
                state=SystemState.IDLE,
                event=SystemEvent.COMPLETED,
                message=result.message or "Task completed",
                nav_state=result.nav_state,
                timestamp=t_now,
            )
            return self._dispatch(
                self._zero_command(t_now), sensors, result.point_cloud
            )

        if result.outcome == TaskOutcome.FAULT:
            active_task.exit()
            self._state = SystemState.FAULT_STOP
            self._fault_message = result.message or "Task fault"
            self._status = SystemStatus(
                state=SystemState.FAULT_STOP,
                event=SystemEvent.FAULT,
                message=self._fault_message,
                nav_state=result.nav_state,
                timestamp=t_now,
            )
            return self._dispatch(
                self._zero_command(t_now), sensors, result.point_cloud
            )

        if rejected_msg is not None:
            self._status = SystemStatus(
                state=self._state,
                event=SystemEvent.REJECTED,
                message=rejected_msg,
                nav_state=result.nav_state,
                timestamp=t_now,
            )
        else:
            self._status = SystemStatus(
                state=self._state,
                event=SystemEvent.RUNNING,
                message=result.message,
                nav_state=result.nav_state,
                timestamp=t_now,
            )
        return self._dispatch(result.command, sensors, result.point_cloud)

    def shutdown(self) -> None:
        """Stop any active task and reset coordinator state to IDLE."""
        was_active = self._stop_active_task()
        self._state = SystemState.IDLE
        self._fault_message = ""
        self._status = SystemStatus(
            state=SystemState.IDLE,
            event=SystemEvent.IDLE,
            message="Shutdown",
            nav_state=None,
            timestamp=self._status.timestamp,
        )
        if was_active and self._locomotion_sink is not None:
            self._locomotion_sink(self._zero_command(self._status.timestamp))
