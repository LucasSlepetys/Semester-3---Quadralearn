# Point Cloud Visualizer (`pc/point_cloud_visualizer.py`)

## What It Does
`PointCloudVisualizer` opens a live 2D Matplotlib window centered on the robot and renders incoming `TelemetryPacket` snapshots. It displays:
* **Robot pose reference:** Robot marker and forward-heading arrow at the origin.
* **Obstacles & boundaries:** LiDAR obstacle points (`PointTag.OBSTACLE`) and camera red-tape boundary points (`PointTag.BOUNDARY`).
* **Goal marker:** Detected ArUco goal position.
* **HUD overlays:** Current navigation state, motion command, and goal status.

The visualizer expects validated `TelemetryPacket` objects (from `pc/telemetry_contracts.py`) and is intended to be driven by an external loop (such as `pc/main.py`).

---

## Public API

### `VisualizerConfig`
Optional configuration dataclass passed to `PointCloudVisualizer(config)`.

| Field | Default | Description |
| :--- | :--- | :--- |
| `max_range_m` | `0.8` | Plot half-width/height in meters (`> 0`). |
| `title` | `"Obstacle Memory"` | Window plot title. |
| `point_size` | `12` | Marker size for obstacle and boundary points. |
| `obstacle_color` | `"tab:blue"` | Color for `PointTag.OBSTACLE` points. |
| `boundary_color` | `"red"` | Color for `PointTag.BOUNDARY` points. |

### `PointCloudVisualizer`

| Method | Description |
| :--- | :--- |
| `start_visualization()` | Opens and initializes the Matplotlib window (safe to call if already open). |
| `update_graph(packet)` | Renders a `TelemetryPacket`. If `packet` is `None`, keeps the window responsive without changing the plotted data. |
| `pump_events()` | Flushes GUI window events when no new data is available, preventing the window from freezing. |
| `is_open() -> bool` | Returns `True` while the window has been started and has not been closed by the user. |
| `close_visualizer()` | Closes the window and releases figure references cleanly (safe to call multiple times). |

---

## Minimal Usage Example

```python
from pc.point_cloud_visualizer import PointCloudVisualizer, VisualizerConfig
from pc.telemetry_receiver import PCWifiReceiver

# 1. Configure and create the visualizer
config = VisualizerConfig(max_range_m=1.0, title="Quadruped Live View")
visualizer = PointCloudVisualizer(config)
receiver = PCWifiReceiver()

# 2. Start the receiver and open the window
receiver.start()
visualizer.start_visualization()

# 3. Drive the update loop until the user closes the window
try:
    while visualizer.is_open():
        packet = receiver.receive()  # Returns TelemetryPacket | None
        visualizer.update_graph(packet)
except KeyboardInterrupt:
    pass
finally:
    visualizer.close_visualizer()
    receiver.close()
```