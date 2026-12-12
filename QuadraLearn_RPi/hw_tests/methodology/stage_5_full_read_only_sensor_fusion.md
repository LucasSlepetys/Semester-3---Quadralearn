# Stage 5: Full Read-Only Sensor Fusion & PC Visualizer

**Script:** `hw_tests/test_05_sensor_fusion.py`

## What This Test Is For

Combines every verified subsystem into a single **read-only** integration test (no walking): live ESP32 IMU tilt feeds `CameraInterface` for tilt-compensated floor projection, live ESP32 odometry feeds `ObstacleMemory` for spatial point shifting, and the fused result streams to the PC visualizer.

## Required Setup

- Stages 1–4 all passed.
- ESP32 connected to the Raspberry Pi via `/dev/ttyUSB0`.
- Red tape and/or an ArUco marker placed in front of the robot.
- PC running `python -m pc.main` from `QuadraLearn_PC/`.

## How to Run

**Stand mode (tests live IMU tilt stabilization, PWM stays OFF):**
```bash
python -m hw_tests.test_05_sensor_fusion --port /dev/ttyUSB0 --pc-ip <PC-IP>
```

**Floor mode (adds `prepare` → `confirm_on_floor` and odometry-shifted `ObstacleMemory`):**
```bash
python -m hw_tests.test_05_sensor_fusion --port /dev/ttyUSB0 --pc-ip <PC-IP> --floor
```

### Step-by-Step Verification

1. **In stand mode:** Watch the PC visualizer while gently pitching and rolling the robot by hand. Projected red-tape and ArUco floor coordinates should stay relatively stationary instead of jumping forward/backward with body tilt.
2. **In floor mode (`--floor`):** Complete the guided `prepare` and `confirm_on_floor` prompts. Verify that `odom` prints live coordinates and that memory points remain stable while standing.
3. Press **`Ctrl+C`** to stop (in `--floor` mode, support the robot when prompted before PWM disables).

## Expected Outcome

- Terminal logs `healthy=True` with live `tilt`, `odom` (in `--floor` mode), `mem_pts`, and `goal`.
- PC visualizer displays stable, tilt-compensated boundary and goal positions.
- All interfaces shut down cleanly on `Ctrl+C`.

## Troubleshooting

- **Projected points move *twice as much* when tilting the robot:** A pitch or roll sign is inverted—re-run Stage 3's tilt sign check.
- **`odom=None` in `--floor` mode:** Confirm `confirm_on_floor` succeeded and re-check Stage 2.
- **PC visualizer lags or disconnects:** Verify WiFi signal strength or lower the loop rate slightly with `--hz 8`.