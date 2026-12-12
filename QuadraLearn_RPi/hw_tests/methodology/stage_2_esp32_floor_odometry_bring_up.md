# Stage 2: ESP32 Floor Odometry Bring-Up & Reset

**Script:** `hw_tests/test_02_esp32_odometry_floor.py`

## What This Test Is For

Verifies the ESP32's floor-gated odometry service directly before introducing the RPi's threaded adapter. It walks you through energizing the legs into standing stance, placing the robot on the floor, verifying stationary odometry stability, and testing live odometry reset.

## Required Setup

- Stage 1 passed.
- Robot starts **on the stand** with enough clear floor space nearby to set it down flat.
- Battery/power supply ready to support standing servos (no walking occurs).

## How to Run

From `QuadraLearn_RPi/` on the Raspberry Pi:

```bash
python -m hw_tests.test_02_esp32_odometry_floor --port /dev/ttyUSB0
```

*(Optional: customize `--sample-s 5 --max-drift-m 0.03`.)*

### Step-by-Step Procedure

1. Follow the prompt to **support the robot on the stand** with feet clear, then press **Enter** to run `prepare`.
2. Wait for the legs to settle into standing stance.
3. Follow the prompt to **set the robot gently and flat on the floor**, then press **Enter** to run `confirm_on_floor`.
4. Keep the robot completely still during the 3-second sampling window.
5. When prompted at the end, **support the robot** before pressing **Enter** to disable PWM.

## Expected Outcome

- Odometry stays `UNAVAILABLE` until `confirm_on_floor` is sent, then switches to `VALID`.
- Poses update monotonically with age $\le 250\text{ ms}$ and stationary XY drift $\le 3\text{ cm}$.
- `odometry/reset` increments `reset_epoch` by 1 and re-zeros $(x, y, \text{yaw})$.
- PWM disables cleanly at the end of the run.

## Troubleshooting

- **`prepare` fails or times out:** Check battery voltage and verify servo calibration/endpoints.
- **Odometry stays `UNAVAILABLE` after `confirm_on_floor`:** Re-run Stage 1 to verify that the IMU and all 12 servo feedback channels are `VALID`.
- **Excessive stationary drift:** Confirm all four feet are seated flat on a non-slip surface and that the robot was not bumped during sampling.