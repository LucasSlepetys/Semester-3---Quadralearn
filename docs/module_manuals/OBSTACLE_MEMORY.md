# Obstacle Memory

`ObstacleMemory` maintains a short-term, robot-centered map of nearby **LiDAR obstacles** and **camera floor boundaries**. It takes raw sensor readings and optional odometry updates, keeps track of what is currently around the robot, removes outdated or out-of-range points, and outputs a single unified `PointCloud` ready for navigation or visualization.

### Operating Modes

* **With odometry shifting (`odometry_shifting=True`, default):** As the robot moves, stored obstacle and boundary points shift to stay accurate relative to the robot's current position. Points from both sensors accumulate over time and fade out after `t_decay_s`.
* **Without odometry shifting (`odometry_shifting=False`):** Odometry is ignored. Camera boundary points always reflect only the latest camera frame, while LiDAR obstacle points stay active for `lidar_sweep_s` so a full sweep remains visible.

---

## Configuration (`ObstacleMemoryConfig`)

Pass an optional `ObstacleMemoryConfig` when creating `ObstacleMemory` to customize its behavior (all fields have sensible defaults):

| Parameter | Default | Purpose |
| :--- | :--- | :--- |
| `odometry_shifting` | `True` | Enable/disable motion shifting and full memory mode. |
| `t_decay_s` | `4.5` | How long points stay in memory when `odometry_shifting=True` (seconds). |
| `lidar_sweep_s` | `4.5` | How long LiDAR points stay in memory when `odometry_shifting=False` (seconds). |
| `memory_max_range_m` | `0.8` | Maximum distance from the robot to accept or keep points (meters). |
| `r_merge_m` | `0.01` | Distance within which nearby readings are treated as the same point (meters). |
| `max_obstacle_points` | `300` | Maximum number of stored LiDAR obstacle points. |
| `max_boundary_points` | `300` | Maximum number of stored camera boundary points. |

---

## Public API (`ObstacleMemory`)

### `update(t_now, odom_pose=None, lidar_points=None, camera_points=None)`
Updates the memory with the latest available sensor data and returns the refreshed point cloud.

* **Inputs:**
  * `t_now` (`float`): Current monotonic time in seconds.
  * `odom_pose` (`OdomPose | None`): Latest robot pose, or `None` if unavailable.
  * `lidar_points` (`PointCloud | None`): New LiDAR obstacle points, or `None`.
  * `camera_points` (`PointCloud | None`): Latest camera boundary points (pass `PointCloud.empty(ts)` for a new frame with no tape), or `None`.
* **Output:** `PointCloud` — Read-only snapshot containing all currently active obstacle and boundary points.
* **When to call:** Once per control loop tick (e.g., at 10 Hz), passing whatever sensor data is available on that tick.

### `get_active_points()`
Returns the most recent point cloud snapshot without modifying the memory.

* **Inputs:** None.
* **Output:** `PointCloud` — The latest snapshot produced by `update()` (or an empty `PointCloud` before the first update).
* **When to call:** Anytime another module (such as telemetry or a visualizer) needs to read the current points outside of the `update()` call.

### `reset()`
Clears all stored obstacle and boundary points and resets internal odometry/camera tracking.

* **Inputs:** None.
* **Output:** `None`.
* **When to call:** When starting a new autonomous run, recovering from a fault, or clearing stale points after a blind turn without odometry.

---

## Minimal Usage Example

```python
import time
from rpi.point_memory.point_cloud_memory import ObstacleMemory, ObstacleMemoryConfig

# 1. Initialize (use defaults, or pass a custom ObstacleMemoryConfig)
memory = ObstacleMemory(
    ObstacleMemoryConfig(odometry_shifting=False, lidar_sweep_s=4.5)
)

# 2. Update once per control-loop tick
t_now = time.monotonic()
snapshot = memory.update(
    t_now=t_now,
    odom_pose=latest_odom,         # OdomPose or None
    lidar_points=latest_lidar,     # PointCloud or None
    camera_points=latest_camera,   # PointCloud or None
)

# 3. Read the latest snapshot anywhere else if needed
current_points = memory.get_active_points()

# 4. Clear memory when starting a new run
memory.reset()
```