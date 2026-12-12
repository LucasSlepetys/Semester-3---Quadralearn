# Stage 6: Direct ESP32 Walking & Odometry Accuracy

**Script:** `hw_tests/test_06_walking_odometry.py`

## What This Test Is For

Verifies the ESP32's walking gait and live odometry accuracy **directly** over `RobotClient` before introducing `SystemCoordinator` or the camera. It runs a short straight-line walk and an in-place yaw turn, checking that odometry stays valid during motion and optionally comparing odometry against a tape measure and protractor.

## Required Setup

- Stages 1–3 passed.
- Robot starts **on the stand**, with at least $1\text{ m}$ of clear, flat, non-slip floor space nearby.
- *(Optional)* Masking tape and a tape measure to mark the starting position and check physical travel distance.

## How to Run

From `QuadraLearn_RPi/` on the Raspberry Pi:

```bash
python -m hw_tests.test_06_walking_odometry --port /dev/serial0
```

**Useful options:**
- Straight-line walk only: `--skip-turn --speed 0.015 --walk-s 10`
- In-place turn only: `--skip-straight --turn-rate 0.060 --turn-s 8`
- Skip manual measurement prompts: `--no-measure`

### Step-by-Step Procedure

1. Follow the prompt to **support the robot on the stand** for `prepare`, then **place it at your starting mark** for `confirm_on_floor`.
2. Press **Enter** to start the straight-line walk ($0.015\text{ m/s}$ for $10\text{ s}$ by default, $\approx 0.15\text{ m}$). The robot stops automatically at the end of the segment.
3. *(Optional)* Measure the physical distance traveled and enter it in meters (or press **Enter** to skip) to print the odometry percentage error.
4. Note the robot's heading and press **Enter** to start the in-place CCW left turn ($0.060\text{ rad/s}$ for $8\text{ s}$, $\approx 27.5^\circ$).
5. *(Optional)* Enter the measured rotation in degrees to compare against `odom.yaw`.
6. Support the robot when prompted at the end before PWM disables.

## Expected Outcome

- ESP32 reports `ready_for_start == True` after `confirm_on_floor`.
- Both segments complete without entering `STATE_FAULT_HOLD` or `STATE_FAULT_STOPPING`.
- Odometry remains `VALID` and fresh ($\le 250\text{ ms}$) throughout walking, moving in the expected $+X$ direction and $+\text{yaw}$ (CCW) direction.
- Walking stops cleanly and PWM disables safely on exit.

## Troubleshooting

- **`ready_for_start == False`:** Check the `readiness_reason` list printed in the terminal (e.g., stale IMU/feedback or floor not confirmed).
- **Robot enters `STATE_FAULT_HOLD` while walking:** Check the `problems` list printed in the terminal (commonly joint limits, foot slip, or low battery voltage under load).
- **Large odometry error vs. tape measure:** Check for foot slippage on smooth floors or loose leg hardware; test on a higher-grip mat if available.