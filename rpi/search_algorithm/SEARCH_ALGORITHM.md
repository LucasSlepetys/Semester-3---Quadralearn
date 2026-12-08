# Search Algorithm

The `search_algorithm` module controls autonomous exploration, obstacle avoidance, and goal approach for the robot. On every control-loop tick, it takes the current local `PointCloud`, optional `OdomPose`, and latest `GoalObservation`, and outputs a `MotionCommand` telling the robot how fast to move forward and turn.

External code only needs to import from `rpi.search_algorithm` (`AutonomousNavigator`, `NavigationConfig`, and `NavState`). Goal tracking and obstacle avoidance are handled internally.

### Operating Modes & States

* **Avoidance Phases (`avoidance_phase`):**
  * **Phase 1 (`1`, default):** Walk-Stop-Turn — walks forward, slows/stops when blocked, pivots toward open space, and scans before resuming.
  * **Phase 2 (`2`):** VFH+ — continuously steers around nearby obstacles and boundaries, with optional billiard-style sweeping during search.
* **Navigation States (`NavState`):**
  * `INACTIVE` — Idle; always outputs zero velocity until `start()` is called.
  * `SEARCH` — Exploring the arena while avoiding obstacles and boundaries.
  * `APPROACH` — Steering toward a detected goal marker (using odometry dead-reckoning if the marker briefly leaves the camera view).
  * `GOAL_REACHED` — Arrived at the goal; outputs zero velocity until `reset()` is called.
  * `FAULT_STOP` — Triggered if required sensor timestamps become stale; outputs zero velocity until `reset()` is called.

---

## Key Configuration (`NavigationConfig`)

Pass an optional `NavigationConfig` to `AutonomousNavigator` to customize behavior. All parameters have sensible defaults; the most commonly adjusted ones are:

| Parameter | Default | Purpose |
| :--- | :--- | :--- |
| `avoidance_phase` | `1` | `1` for Walk-Stop-Turn, `2` for VFH+. |
| `odometry_shifting` | `True` | Set to `False` when running without odometry-shifted spatial memory. |
| `max_forward_m_s` | `0.05` | Maximum forward speed command (m/s). |
| `max_turn_rad_s` | `0.2618` | Maximum turning speed command (rad/s). |
| `sensor_timeout_s` | `0.50` | Max allowed sensor age before triggering `FAULT_STOP` (`None` disables the watchdog). |
| `scan_duration_s` | `2.0` | Stationary scan duration at startup and after pivots (`None` or `0.0` disables scanning). |
| `arrival_threshold_m` | `0.05` | Distance to goal considered reached (meters). |

*(Additional Phase 1, Phase 2 VFH+, and goal-approach tuning parameters are available on `NavigationConfig` with defaults pre-configured.)*

---

## Public API (`AutonomousNavigator`)

### `start()`

Activates autonomous navigation from `INACTIVE`, transitioning into `SEARCH` (beginning with an initial scan if `scan_duration_s` is enabled).

* **Inputs:** None.
* **Output:** `None`.
* **When to call:** Once when starting an autonomous run.

### `step(point_cloud, odom_pose, goal_observation, timestamps, t_now)`

Runs one navigation cycle and computes the next motion command.

* **Inputs:**
  * `point_cloud` (`PointCloud`): Current robot-centered obstacle and boundary points (e.g., from `ObstacleMemory`).
  * `odom_pose` (`OdomPose | None`): Latest cumulative robot pose, or `None` if unavailable.
  * `goal_observation` (`GoalObservation | None`): Latest camera goal observation, or `None`.
  * `timestamps` (`Mapping[str, float] | None`): Latest monotonic timestamps of active sensors (e.g., `{"camera": cam_ts}`) for the freshness watchdog, or `None` if `sensor_timeout_s` is disabled.
  * `t_now` (`float`): Current monotonic time in seconds.
* **Output:** `MotionCommand` — Clamped forward and turn velocity command (`source="AUTONOMOUS"`).
* **When to call:** Once per control-loop tick (e.g., at 10 Hz).

### `state` *(read-only property)*

Returns the navigator's current `NavState` enum value (`INACTIVE`, `SEARCH`, `APPROACH`, `GOAL_REACHED`, or `FAULT_STOP`).

* **Output:** `NavState`.
* **When to call:** Anytime the caller needs to check mission status (for example, to detect `GOAL_REACHED` or `FAULT_STOP`).

### `get_debug_state()`

Returns a lightweight dictionary of HUD-relevant navigation status fields.

* **Inputs:** None.
* **Output:** `dict[str, Any]` containing `"state"`, `"motion_phase"`, and `"scan_time_remaining_s"`.
* **When to call:** Whenever sending telemetry or updating a status display.

### `stop()` / `reset()`

Stops navigation, returns to `INACTIVE`, and clears all internal tracking state (goal lock, scan timers, and pivot progress).

* **Inputs:** None.
* **Output:** `None`.
* **When to call:** When stopping an autonomous run, switching to manual control, or recovering from `FAULT_STOP` / `GOAL_REACHED`.

---

## Minimal Usage Example

```python
import time
from rpi.search_algorithm import AutonomousNavigator, NavigationConfig, NavState

# 1. Initialize (use defaults, or pass a custom NavigationConfig)
navigator = AutonomousNavigator(
    NavigationConfig(avoidance_phase=1, odometry_shifting=False)
)

# 2. Start autonomous search
navigator.start()

# 3. Step once per control-loop tick
t_now = time.monotonic()
cmd = navigator.step(
    point_cloud=latest_cloud,              # PointCloud
    odom_pose=latest_odom,                 # OdomPose or None
    goal_observation=latest_goal,          # GoalObservation or None
    timestamps={"camera": cam_timestamp},  # Mapping[str, float] or None
    t_now=t_now,
)

# 4. Read status for control logic or HUD telemetry
if navigator.state == NavState.GOAL_REACHED:
    navigator.stop()

hud_info = navigator.get_debug_state()
```