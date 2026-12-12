# Stage 8: `ManualGoalTask` via `SystemCoordinator`

**Script:** `hw_tests/test_08_manual_goal_task.py`

## What This Test Is For

Verifies `ManualGoalTask` executing a single commanded distance and/or rotation through `SystemCoordinator` and `Esp32Interface`. Supports both **closed-loop odometry** (default) and **open-loop timed** (`--open-loop`) modes.

> **Warning:** `ManualGoalTask` intentionally ignores obstacles. Ensure the path ahead is completely clear.

## Required Setup

- Stages 6–7 passed.
- Clear floor space of at least $1\text{ m}$ in front of the robot.

## How to Run

**1. Dry-run first (verifies coordinator lifecycle without walking):**
```bash
python -m hw_tests.test_08_manual_goal_task --port /dev/serial0 --distance 0.15 --open-loop --dry-run
```

**2. Closed-loop forward goal ($0.15\text{ m}$ using ESP32 odometry, $\approx 10\text{ s}$ at $0.015\text{ m/s}$):**
```bash
python -m hw_tests.test_08_manual_goal_task --port /dev/serial0 --distance 0.15
```

**3. Closed-loop $90^\circ$ CCW left turn ($\approx 26\text{ s}$ at $0.060\text{ rad/s}$):**
```bash
python -m hw_tests.test_08_manual_goal_task --port /dev/serial0 --distance 0.0 --angle-deg 90
```

**4. Open-loop timed walk ($0.15\text{ m}$ without odometry feedback):**
```bash
python -m hw_tests.test_08_manual_goal_task --port /dev/serial0 --distance 0.15 --open-loop
```

### Step-by-Step Procedure

1. Complete the guided `prepare` and `confirm_on_floor` prompts.
2. The script resets odometry, starts walking, and automatically executes the commanded `--distance` and/or `--angle-deg`.
3. Watch the robot complete the goal and come to a stop automatically.
4. Support the robot when prompted at the end before PWM disables.

## Expected Outcome

- `ManualGoalTask` transitions from `RUNNING` to `COMPLETED` within `--timeout-s` (default $45\text{ s}$).
- The robot stops walking cleanly as soon as the goal is reached.
- Terminal prints the final odometry delta (`dist` and `dyaw`) closely matching the requested target.

## Troubleshooting

- **Task immediately reports `FAULT` (`Odometry unavailable`):** In closed-loop mode, `ManualGoalTask` faults if `get_odom()` returns `None`. Re-verify Stage 2/6 floor odometry, or test with `--open-loop` to isolate motion from odometry.
- **Goal times out before completing:** Increase `--timeout-s` or check if the robot is slipping on the floor so odometry distance advances too slowly.