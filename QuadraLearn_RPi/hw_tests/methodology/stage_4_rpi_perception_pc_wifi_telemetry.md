# Stage 4: RPi Perception (Camera + Memory) & PC WiFi Telemetry

**Script:** `hw_tests/test_04_rpi_perception_wifi.py`

## What This Test Is For

Verifies the Raspberry Pi's vision pipeline (`CameraInterface` + `ObstacleMemory`) and the RPi→PC UDP telemetry link **completely independently of the ESP32**. This isolates camera focus, room lighting, red-tape color thresholds, ArUco marker detection, and WiFi firewall issues before combining them with ESP32 sensors.

## Required Setup

- Raspberry Pi powered with PiCamera2 connected (ESP32 does **not** need to be connected).
- Red boundary tape and/or an ArUco target marker placed in the camera's field of view.
- *(Optional)* PC on the same WiFi network running the visualizer from `QuadraLearn_PC/`:
  ```powershell
  python -m pc.main
  ```

## How to Run

**Terminal-only check:**
```bash
python -m hw_tests.test_04_rpi_perception_wifi
```

**With live 2D PC visualizer:**
```bash
python -m hw_tests.test_04_rpi_perception_wifi --pc-ip <PC-IP> --telemetry-port 5005
```

*(Optional: add `--duration-s 10` to auto-exit after 10 seconds instead of using `Ctrl+C`.)*

## Expected Outcome

- PiCamera2 starts and captures frames continuously (`frames` count increases every second).
- Terminal prints live `cam_pts`, `mem_pts`, and ArUco `goal` coordinates when the marker is in view.
- On the PC visualizer, red-tape boundary points and the ArUco goal appear at approximately the right $(x, y)$ distances in front of the robot.

## Troubleshooting

- **Camera fails to start:** Verify the ribbon cable and test with `rpicam-hello` on the Pi; confirm `python3-picamera2` is installed.
- **No red-tape points (`cam_pts=0`):** Check room lighting and glare on the tape; verify the tape is on the floor within the camera's view.
- **PC visualizer shows nothing:** Confirm `<PC-IP>` is correct, both devices are on the same network, and Windows Firewall allows inbound UDP on port `5005`.