# Stage 9: `AutonomousSearchTask` Arena Integration

**Script:** `hw_tests/test_09_autonomous_search_task.py`

## What This Test Is For

Full end-to-end integration test of the autonomous search stack: `CameraInterface` (with live IMU tilt compensation) + `ObstacleMemory` (with odometry shifting) + `AutonomousNavigator` + `SystemCoordinator` + `Esp32Interface` + live PC 2D visualizer telemetry.

> **Warning:** TF-Luna LiDAR is not enabled yet. Red-tape floor boundaries and ArUco goals are active, but **physical obstacles are not detected**. Keep the arena clear of un-taped physical obstacles and stay ready to press `Ctrl+C`.

## Required Setup

- Stages 1–8 all passed.
- A small flat arena bordered with **red floor tape**, with an **ArUco target marker** placed inside.
- PC on the same WiFi network running the live 2D visualizer from `QuadraLearn_PC/`:
  ```powershell
  python -m pc.main
  ```

## How to Run

**1. Dry-run in the arena first (full perception & navigator decisions, NO walking):**
```bash
python -m hw_tests.test_09_autonomous_search_task --port /dev/serial0 --pc-ip <PC-IP> --dry-run
```

**2. Live autonomous search (Phase 1 Walk-Stop-Turn, odometry shifting ON):**
```bash
python -m hw_tests.test_09_autonomous_search_task --port /dev/serial0 --pc-ip <PC-IP> --avoidance-phase 1
```

**3. Live autonomous search (Phase 2 VFH+):**
```bash
python -m hw_tests.test_09_autonomous_search_task --port /dev/serial0 --pc-ip <PC-IP> --avoidance-phase 2
```

*(Optional: add `--no-odometry-shifting` to compare memory behavior without odometry shifting, or adjust `--timeout-s` [default `240 s`; `0` for no time limit].)*

### Step-by-Step Procedure

1. Complete the guided `prepare` and `confirm_on_floor` prompts, placing the robot inside the red-taped arena.
2. Monitor the PC 2D visualizer (`pc.main`) and the Pi terminal as `nav` transitions through `SEARCH` → `APPROACH` → `GOAL_REACHED`.
3. When the robot reaches the ArUco marker (or if you press **`Ctrl+C`**), walking stops automatically.
4. Support the robot when prompted before PWM disables.

## Expected Outcome

- Terminal logs `nav=SEARCH`, detects red-tape boundaries (`cam_pts > 0`), avoids crossing the tape, switches to `nav=APPROACH` when the ArUco marker is spotted, and finishes with `AutonomousSearchTask reached ArUco GOAL_REACHED`.
- PC visualizer shows stable red-tape boundaries, odometry-shifted memory points, and the ArUco goal position throughout the run.
- All interfaces shut down cleanly on completion or `Ctrl+C`.

## Troubleshooting

- **Robot ignores red tape or misses the ArUco marker:** Re-run Stage 4 (`test_04_rpi_perception_wifi.py`) in the same room lighting to verify `cam_pts` and ArUco detection before walking.
- **Boundary points smear or drift while turning:** Re-check Stage 3 (IMU tilt signs) and Stage 6 (odometry accuracy), or test temporarily with `--no-odometry-shifting`.
- **Navigator enters `FAULT_STOP`:** Check the terminal message—this usually indicates stale camera frames or a sensor timeout.