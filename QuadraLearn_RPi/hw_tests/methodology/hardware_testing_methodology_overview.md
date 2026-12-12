# Hardware Bring-Up Testing Methodology

## Purpose

The `hw_tests/` suite verifies the QuadraLearn robot **one layer at a time** before running full autonomous or teleoperated missions. Instead of troubleshooting the ESP32, serial link, camera, odometry, WiFi, and walking locomotion all at once, you progress through nine incremental stages. If Stage $N$ passes and Stage $N+1$ fails, the issue is isolated to the single layer added in Stage $N+1$.

> **Scope:** Stages 1–5 verify communication, sensing, odometry, perception, and PC telemetry with **no walking**. Stages 6–9 verify direct ESP32 walking, odometry accuracy, and each individual `SystemCoordinator` task (`ManualTeleopTask`, `ManualGoalTask`, and `AutonomousSearchTask`). The TF-Luna LiDAR is not yet enabled in this phase.

---

## General Prerequisites

Before starting Stage 1, make sure:

1. **ESP32 Firmware:** The `robot` environment from `QuadraLearn_ESP32/` is flashed onto the ESP32.
2. **Raspberry Pi Deployment:** The `QuadraLearn_RPi/` folder (containing both `rpi/` and `hw_tests/`) is copied to the Raspberry Pi, and dependencies from `requirements.txt` (plus system `python3-picamera2`) are installed.
3. **GPIO UART Connection & Permissions:**
   - ESP32 UART pins (**GPIO 21** and **GPIO 43**) are wired to the Raspberry Pi's hardware UART pins with a **common GND**.
   - On the Raspberry Pi, hardware serial is enabled and the **serial login shell is disabled** (via `raspi-config`).
   - Your Pi user is in the `dialout` group. Use `--port /dev/serial0` (or `/dev/ttyAMA0` on Pi 5; use `/dev/ttyUSB0` only if bench-testing over USB).
4. **Working Directory:** Run every command over SSH from inside `QuadraLearn_RPi/`.

---

## The 9-Stage Bring-Up Ladder

| Stage | Guide | What It Verifies | Robot Placement | Servos (Power / PWM) |
| :--- | :--- | :--- | :--- | :--- |
| **1** | [stage_1_esp32_link_read_only_sensors.md](stage_1_esp32_link_read_only_sensors.md) | UART link, heartbeats, IMU, servo feedback, stand-mode odometry gating | On stand | Power ON / PWM OFF |
| **2** | [stage_2_esp32_floor_odometry_bring_up.md](stage_2_esp32_floor_odometry_bring_up.md) | Guided `prepare` → `confirm_on_floor`, live floor odometry & reset | Stand → Floor | Power ON / PWM ON (guided) |
| **3** | [stage_3_rpi_esp32interface_tilt_signs.md](stage_3_rpi_esp32interface_tilt_signs.md) | RPi background polling thread, non-blocking getters, IMU tilt signs | Stand (optional Floor) | Power ON / PWM OFF (ON with `--floor`) |
| **4** | [stage_4_rpi_perception_pc_wifi_telemetry.md](stage_4_rpi_perception_pc_wifi_telemetry.md) | RPi-only camera, red-tape & ArUco detection, `ObstacleMemory`, PC WiFi | Pi powered only | N/A |
| **5** | [stage_5_full_read_only_sensor_fusion.md](stage_5_full_read_only_sensor_fusion.md) | Full read-only fusion: ESP32 IMU/Odometry + Camera + Memory + PC Visualizer | Stand → Floor | Power ON / PWM OFF (ON with `--floor`) |
| **6** | [stage_6_direct_esp32_walking_odometry_accuracy.md](stage_6_direct_esp32_walking_odometry_accuracy.md) | Direct ESP32 straight-line walking, in-place turning & odometry accuracy | Stand → Clear Floor | Power ON / PWM ON (walking) |
| **7** | [stage_7_manualteleoptask_via_systemcoordinator.md](stage_7_manualteleoptask_via_systemcoordinator.md) | `ManualTeleopTask`, PC keyboard UDP sender, deadman stop & locomotion sink | Stand → Clear Floor | Power ON / PWM ON (`--dry-run` first) |
| **8** | [stage_8_manualgoaltask_via_systemcoordinator.md](stage_8_manualgoaltask_via_systemcoordinator.md) | `ManualGoalTask` closed-loop (odometry) & open-loop distance/turn execution | Stand → Clear Floor | Power ON / PWM ON (`--dry-run` first) |
| **9** | [stage_9_autonomoussearchtask_arena_integration.md](stage_9_autonomoussearchtask_arena_integration.md) | Full `AutonomousSearchTask` arena run (Camera + Memory + Navigator + ESP32) | Stand → Taped Arena | Power ON / PWM ON (`--dry-run` first) |

---

## Safety Reminders

- **Always support the robot** before confirming `prepare` (legs move into stance) or `disable_pwm` (servos release hold).
- **Use `--dry-run` first** on Stages 7, 8, and 9 to verify commands, deadman stops, and camera/navigator decisions before letting the robot walk.
- **Pressing `Ctrl+C`** safely stops walking (`locomotion/stop`) and prompts you to support the robot before disabling PWM.
- **No physical obstacle avoidance yet:** Until the TF-Luna LiDAR is integrated, keep the walking area clear of un-taped physical obstacles.