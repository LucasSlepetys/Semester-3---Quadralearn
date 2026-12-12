# Stage 7: `ManualTeleopTask` via `SystemCoordinator`

**Script:** `hw_tests/test_07_teleop_task.py`

## What This Test Is For

Verifies PC-to-RPi keyboard teleoperation end-to-end: `RPiTeleopReceiver` (UDP port `5006`), `ManualTeleopTask` (including its $0.40\text{ s}$ deadman stop), `SystemCoordinator`, and `Esp32Interface.send_motion_command`.

## Required Setup

- Stage 6 passed.
- PC on the same WiFi network ready to run the keyboard sender from `QuadraLearn_PC/`:
  ```powershell
  python -m pc.teleop_sender --rpi-ip <RPI-IP> --port 5006
  ```
- *(Optional)* PC running `python -m pc.main` if you also pass `--pc-ip <PC-IP>` for telemetry.
- Clear floor space around the robot.

## How to Run

**1. Dry-run first (robot stays stationary — verifies UDP keys & deadman stop):**
```bash
python -m hw_tests.test_07_teleop_task --port /dev/serial0 --teleop-port 5006 --dry-run
```

**2. Live walking teleop:**
```bash
python -m hw_tests.test_07_teleop_task --port /dev/serial0 --teleop-port 5006
```

*(Optional: add `--pc-ip <PC-IP>` to stream telemetry, or adjust `--max-forward` [default `0.015 m/s`] / `--max-turn` [default `0.060 rad/s`].)*

### Step-by-Step Procedure

1. Complete the guided `prepare` and `confirm_on_floor` prompts (skipped in `--dry-run`).
2. Start `pc.teleop_sender` on your PC.
3. Press and hold **`W`/`S`** (forward/backward) and **`A`/`D`** (turn left/right) in short bursts, then release all keys to confirm the robot stops promptly.
4. Press **`Ctrl+C`** on the Pi terminal to stop walking and disable PWM safely.

## Expected Outcome

- Terminal logs non-zero `cmd=(forward, turn)` values while keys are held and returns to `(0.000, 0.000)` within $0.40\text{ s}$ when keys are released.
- In live mode, the robot walks smoothly in response to `W`/`S`/`A`/`D` without ESP32 faults or `motion_err` messages.
- On `Ctrl+C`, both checks pass (`Received at least one non-zero teleop motion command` and `Deadman / key-release returned command to zero`).

## Troubleshooting

- **Commands stay `(0.000, 0.000)` while pressing keys:** Verify `<RPI-IP>` and port `5006` in `pc.teleop_sender`, confirm both devices are on the same network, and ensure the `teleop_sender` window has keyboard focus.
- **Robot keeps moving briefly or feels laggy:** Check WiFi latency; the deadman timeout automatically zeroes commands after $0.40\text{ s}$ of silence.