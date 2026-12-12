# System Coordinator (`rpi/coordinator/`)

## What It Does

`SystemCoordinator` is the top-level state machine that orchestrates the robot's operating modes and acts as the single dispatcher for `MotionCommand` outputs:

* **Mode & task management:** Switches cleanly between `IDLE`, `AUTONOMOUS_SEARCH`, `MANUAL_GOAL`, `MANUAL_TELEOP`, and `FAULT_STOP` in response to `TaskRequest` inputs.
* **Strict safety & cleanup:** Rejects new `START` requests while busy (requiring an explicit `STOP` first), automatically returns to `IDLE` on task completion, and forces zero-velocity commands on `IDLE`, `STOP`, completion, or fault.
* **Centralized dispatch:** Sends every tick's gated `MotionCommand` to an optional `locomotion_sink` and streams a `TelemetryPacket` to an optional `RPiWifiSender`.

## Public API

### `SystemCoordinator` (`system_coordinator.py`)

Constructed with `SystemCoordinator(tasks, telemetry_sender=None, locomotion_sink=None)`, where `tasks` maps each supported `SystemState` to a `BaseTask` instance.

| Member | Description |
| :--- | :--- |
| `step(sensors, pending_request=None) -> tuple[MotionCommand, SystemStatus]` | Processes an optional `TaskRequest`, steps the active task using the latest `SensorSnapshot`, dispatches outputs, and returns `(cmd, status)`. |
| `shutdown()` | Cleanly exits any active task, resets state to `IDLE`, and emits a zero-velocity stop command if a task was running. |
| `state -> SystemState` | Read-only property returning the current top-level FSM state. |
| `status -> SystemStatus` | Read-only property returning the latest `SystemStatus` snapshot (`state`, `event`, `message`, `nav_state`, `timestamp`). |

### Supporting Types & Built-in Tasks (`tasks.py`)

| Class | Description |
| :--- | :--- |
| `SensorSnapshot` | Single-tick input bundle passed to `coordinator.step()`: `t_now`, `camera_cloud`, `goal_obs`, plus optional `lidar_cloud` and `odom_pose`. |
| `AutonomousSearchTask(memory, navigator)` | Runs `ObstacleMemory` and `AutonomousNavigator` until the goal is reached, stopped, or faulted. |
| `ManualGoalTask(config=None)` | Executes finite distance/turn goals (open-loop or odometry-based via `ManualGoalConfig`, defaulting to `0.015 m/s` / `0.060 rad/s`, capped at `0.016 m/s` / `0.065 rad/s`) and returns to `IDLE` upon completion. |
| `ManualTeleopTask(receiver, config=None)` | Runs non-blocking 2-DOF (`W`/`S`/`A`/`D`) PC keyboard teleoperation via `RPiTeleopReceiver` and `ManualTeleopConfig` (default `0.015 m/s` / `0.060 rad/s`, `0.40 s` dead-man timeout) until stopped. |
| `BaseTask` | Abstract base class (`enter`, `step`, `exit`) for adding custom task modes. |

## Minimal Usage Example

```python
import time
from rpi.contracts import SystemState, TaskRequest
from rpi.coordinator import (
    AutonomousSearchTask,
    ManualGoalTask,
    ManualTeleopTask,
    SensorSnapshot,
    SystemCoordinator,
)
from rpi.navigation import AutonomousNavigator
from rpi.point_memory.point_cloud_memory import ObstacleMemory
from rpi.pc_comm.teleop_receiver import RPiTeleopReceiver
from rpi.pc_comm.telemetry_sender import RPiWifiSender, SenderConfig
from rpi.sensors.camera_interface import CameraInterface

# 1. Create hardware interfaces and task handlers
cam = CameraInterface()
sender = RPiWifiSender(SenderConfig(pc_ip="192.168.1.50"))
tasks = {
    SystemState.AUTONOMOUS_SEARCH: AutonomousSearchTask(
        ObstacleMemory(), AutonomousNavigator()
    ),
    SystemState.MANUAL_GOAL: ManualGoalTask(),
    SystemState.MANUAL_TELEOP: ManualTeleopTask(RPiTeleopReceiver()),
}
coordinator = SystemCoordinator(tasks=tasks, telemetry_sender=sender)

# 2. Start hardware and run the tick loop
cam.start()
sender.connect()
pending_req: TaskRequest | None = TaskRequest.start(SystemState.AUTONOMOUS_SEARCH)

try:
    while True:
        t_now = time.monotonic()
        goal_obs, camera_cloud = cam.get_latest()
        sensors = SensorSnapshot(
            t_now=t_now,
            camera_cloud=camera_cloud,
            goal_obs=goal_obs,
        )

        cmd, status = coordinator.step(sensors, pending_request=pending_req)
        pending_req = None  # Only send each request once

        time.sleep(0.1)
except KeyboardInterrupt:
    pass
finally:
    coordinator.shutdown()
    cam.stop()
    sender.close()
```