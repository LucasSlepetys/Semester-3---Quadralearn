# Stage 3: RPi `Esp32Interface` Thread, Tilt Signs & Commands

**Script:** `hw_tests/test_03_esp32_interface.py`

## What This Test Is For

Verifies the Raspberry Pi's background `Esp32Interface` adapter—confirming that its polling thread stays healthy, its getters return cached data without blocking the main loop, IMU roll/pitch sign conventions match the camera projection frame, and serialized commands work safely while polling is active.

## Required Setup

- Stages 1–2 passed.
- Robot **on the stand** (for default stand mode), or with floor space ready if using `--floor`.

## How to Run

**Stand mode (recommended first — PWM stays OFF):**
```bash
python -m hw_tests.test_03_esp32_interface --port /dev/ttyUSB0
```

**Full floor mode (also tests `prepare`, `confirm_on_floor`, `get_odom`, `reset`, and `disable_pwm`):**
```bash
python -m hw_tests.test_03_esp32_interface --port /dev/ttyUSB0 --floor
```

*(Add `--skip-tilt-check` if you want to skip the manual tilting prompts.)*

### Step-by-Step Procedure

1. Let the 2-second non-blocking read check complete automatically.
2. When prompted for the **IMU Tilt Sign Check**:
   - Hold the robot **level** and press **Enter**.
   - Tilt the robot **nose down** (~15–25°) and press **Enter**.
   - Tilt the robot **left side up** (~15–25°) and press **Enter**.
3. If `--floor` is enabled, follow the guided prompts for `prepare`, floor placement, and supporting the robot before PWM disables.

## Expected Outcome

- Non-blocking getters complete in $< 5\text{ ms}$ with `is_healthy == True`.
- Nose-down tilt produces a **positive pitch** delta; left-side-up tilt produces a **positive roll** delta.
- With `--floor`, `get_odom()` returns a fresh pose, `request_odometry_reset()` increments `reset_epoch` without stalling polling, and `disable_pwm` clears `get_odom()` to `None`.

## Troubleshooting

- **Tilt sign check fails (negative delta instead of positive):** The IMU mounting orientation or axis sign does not match the body frame ($+X$ forward, $+Y$ left, $+Z$ up). Do not proceed to Stage 5 until this is corrected, or camera tilt compensation will tilt in the wrong direction.
- **Getters slow or `is_healthy == False`:** Check `last_error` printed in the terminal output for serial disconnect or timeout details.