# Stage 1: ESP32 Link, Heartbeats & Read-Only Sensors

**Script:** `hw_tests/test_01_esp32_link.py`

## What This Test Is For

Verifies the foundational serial connection between the Raspberry Pi and the ESP32 **with servo power off**. It confirms that the right firmware is flashed, heartbeats stay stable without brownouts, the IMU and all 12 servo feedback channels report fresh data, and odometry stays safely gated while the robot is off the floor.

## Required Setup

- Robot placed securely **on the stand** (all feet clear of the ground).
- ESP32 connected to the Raspberry Pi via the USB-to-UART port (`/dev/ttyUSB0`).
- Servo PWM remains **OFF** for the entire test.

## How to Run

From `QuadraLearn_RPi/` on the Raspberry Pi:

```bash
python -m hw_tests.test_01_esp32_link --port /dev/ttyUSB0
```

*(Optional: add `--hold-s 15` for a longer heartbeat stability check.)*

## Expected Outcome

All checks print `[PASS]` and the final summary reads `RESULT [PASS]`:

- UART connects and firmware advertises `odometry/get_snapshot`.
- Heartbeats hold steady for 5 seconds with an unchanged `boot_id`.
- IMU roll, pitch, and yaw are `VALID` and fresh ($\le 250\text{ ms}$).
- All 12 servo potentiometer feedback channels are `VALID` and fresh.
- Odometry reports `UNAVAILABLE` with `null` pose, and `odometry/reset` is rejected with `ODOM_NOT_ON_FLOOR`.

## Troubleshooting

- **Cannot open `/dev/ttyUSB0`:** Check the USB cable, run `ls /dev/ttyUSB*` to confirm the port name, and ensure your user is in the `dialout` group.
- **Odometry route not registered:** Re-flash the ESP32 using the `robot` environment in `QuadraLearn_ESP32/`.
- **`boot_id` changed during hold:** The ESP32 rebooted—check power supply stability and USB cable quality.
- **IMU or feedback channels invalid/stale:** Check the BNO08x IMU wiring or the specific joint potentiometer reported in the `[FAIL]` output.