# Hardware Bring-Up Testing Methodology

## Purpose

The `hw_tests/` suite verifies the QuadraLearn robot **one layer at a time** before running full autonomous or teleoperated missions. Instead of troubleshooting the ESP32, serial link, camera, odometry, and WiFi all at once, you progress through five incremental stages. If Stage $N$ passes and Stage $N+1$ fails, the issue is isolated to the single layer added in Stage $N+1$.

> **Scope:** These tests verify communication, sensing, odometry, perception, and PC telemetry. Walking locomotion and the TF-Luna LiDAR are excluded from this bring-up phase.

---

## General Prerequisites

Before starting Stage 1, make sure:

1. **ESP32 Firmware:** The `robot` environment from `QuadraLearn_ESP32/` is flashed onto the ESP32.
2. **Raspberry Pi Deployment:** The `QuadraLearn_RPi/` folder (containing both `rpi/` and `hw_tests/`) is copied to the Raspberry Pi, and dependencies from `requirements.txt` (plus system `python3-picamera2`) are installed.
3. **Serial Permissions:** Your Pi user has access to the USB-to-UART port (typically `/dev/ttyUSB0`, member of the `dialout` group).
4. **Working Directory:** Run every command over SSH from inside `QuadraLearn_RPi/`.

---

## The 5-Stage Bring-Up Ladder

| Stage | Guide | What It Verifies | Robot Placement | Servos (PWM) |
| :--- | :--- | :--- | :--- | :--- |
| **1** | [01_esp32_link.md](01_esp32_link.md) | UART link, heartbeats, IMU, servo feedback, stand-mode odometry gating | On stand | OFF |
| **2** | [02_esp32_odometry_floor.md](02_esp32_odometry_floor.md) | Guided `prepare` → `confirm_on_floor`, live floor odometry & reset | Stand → Floor | ON (guided) |
| **3** | [03_esp32_interface.md](03_esp32_interface.md) | RPi background polling thread, non-blocking getters, IMU tilt signs | Stand (optional Floor) | OFF (ON with `--floor`) |
| **4** | [04_rpi_perception_wifi.md](04_rpi_perception_wifi.md) | RPi-only camera, red-tape & ArUco detection, `ObstacleMemory`, PC WiFi | Pi powered only | N/A |
| **5** | [05_sensor_fusion.md](05_sensor_fusion.md) | Full read-only fusion: ESP32 IMU/Odometry + Camera + Memory + PC Visualizer | Stand → Floor | OFF (ON with `--floor`) |

---

## Safety Reminders

- **Always support the robot** before confirming `prepare` (legs move into stance) or `disable_pwm` (servos release hold).
- **Pressing `Ctrl+C`** safely stops the test and prompts you to support the robot before disabling PWM.