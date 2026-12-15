from __future__ import annotations

try:
    from .system_coordinator import SystemCoordinator
    from .tasks import (
        AutonomousSearchTask,
        BaseTask,
        ManualGoalConfig,
        ManualGoalTask,
        ManualTeleopConfig,
        ManualTeleopTask,
        SensorSnapshot,
        SequenceTask,
        TaskOutcome,
        TaskStepResult,
        build_routine_steps,
    )
except ImportError:
    from rpi.coordinator.system_coordinator import (  # pyright: ignore[reportMissingImports]
        SystemCoordinator,
    )
    from rpi.coordinator.tasks import (  # pyright: ignore[reportMissingImports]
        AutonomousSearchTask,
        BaseTask,
        ManualGoalConfig,
        ManualGoalTask,
        ManualTeleopConfig,
        ManualTeleopTask,
        SensorSnapshot,
        SequenceTask,
        TaskOutcome,
        TaskStepResult,
        build_routine_steps,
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
    "SystemCoordinator",
    "TaskOutcome",
    "TaskStepResult",
    "build_routine_steps",
]
