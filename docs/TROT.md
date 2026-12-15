# QuadraLearn walking trot

The ESP32 boots in crawl. The updated Pi selects **trot at 100%** on a healthy disarmed connection. Start stays off. See [PHASE1.md](PHASE1.md) for the autonomous setup. Trot alternates front left with rear right, then front right with rear left. All four feet touch down between diagonal pairs. The ESP32 plans the steps locally. The Pi sends a requested speed and yaw rate.

**Use a catch harness, an independent way to cut servo power and an open, level floor for the first tests.** Someone must watch the robot and power supply. Keep hands away from moving links. A fall, slip, overload or stalled servo is possible even if every mathematical check passes. The software has no motor temperature sensor. A hold, pause or stop can keep the servos powered and hot.

## Upgrading from the first trot version

The larger turn already works on the expo robot. Keep that firmware for Phase 1. The following upgrade notes apply to earlier boards. After uploading the robot firmware, restart the Pi program so it reads the new limits from `system/get_info`. The PC controls are unchanged. At 100%, check that the gait acknowledgement shows **0.1200 m/s and 0.6000 rad/s**. A 100% reading of 0.1800 rad/s means the old limit is still in use.

Use **A or D alone** to pivot in place. Start with short taps at 25%, then try 50% and 75% before 100%. For each change, leave teleop, send `stop`, wait for the stance to settle and Start to switch off, then select the new percentage. The old full turn rate is available at `gait trot 30`. This also reduces straight speed to 30%.

## Get the right programs running

1. For the expo robot use the two [Phase 1 commands](PHASE1.md) and skip the firmware step below. For an older robot use the updated ESP32, Pi and PC files together. Keep the current robot's measured `lib/Configuration/src/installed_endpoints.cpp`. If transferring through Git, include your local calibration changes and the new controller files.
2. In `QuadraLearn_ESP32` build with `pio run -e robot`. The current default environment is `feedback_capture`, which cannot walk. After a successful build, secure the chassis with servo power isolated before using `pio run -e robot -t upload` on the correct board. The host tests passed for the new gait. The Windows test environment could not launch the Xtensa compiler, so target compilation and timing are still unverified.
3. For a manual test without the map, launch the Pi stack from `QuadraLearn_RPi` in idle mode. For the configured serial device, a minimal command is `python3 -m rpi.main --esp32-port /dev/serial0 --initial-mode idle --enable-cmd-server --enable-teleop --no-enable-telemetry`. Keep your existing camera and Luna options if needed.
4. From `QuadraLearn_PC`, run `python -m pc.main --operator --no-telemetry --rpi-ip PI_IP` with the Pi's address in place of `PI_IP`. Use the operator console to send the following commands **one at a time**. Wait for each acknowledgement. If one fails, stop and inspect `status`.

## First run

| Command | What to check |
| --- | --- |
| `status` | Confirm a healthy ESP32 link, idle task and Start off. Check the physical power cutoff before enabling motion. |
| `gait trot 25` | Expect the trot acknowledgement with 0.030 m/s and 0.150 rad/s. Selection clears any old velocity. |
| `prepare` | Support the chassis and allow clearance for the legs. Wait for the standing pose. Check joint directions and listen for buzzing. |
| `floor` | Confirm only when all feet are on a level surface, with the harness ready to catch the chassis. |
| `start` | Arms the chosen gait. Keep the keys released. |
| `teleop` | Tap W for 1–2 seconds, release and watch the landing. S is reverse. Test A and D separately. |
| Enter, then `status` | Enter leaves teleop and requests a pause. The ESP32 keeps Start active. Check gait, faults and timing. |
| `stop` | Wait for the feet to return to nominal stance and Start to turn off. This can take several seconds. |
| `gait crawl` | Returns to the original WASD limits. For a new trial choose `gait trot 50` instead. Use `start` and `teleop` again. |

Releasing WASD, losing UDP packets, Enter, `pause` and a zero-motion request **do not unlock selection**. The ESP32 accepts a selection before Start or after an explicit completed STOP. The PC command `stop` now sends the same real STOP as `home`. Let the Pi return to idle. A fault hold also keeps selection locked. Do not recover a tipped or jammed robot by commanding another step.

If the robot leans progressively, drags a foot, buzzes, heats quickly, draws excessive current or loses control, end the trial. Cut servo power immediately if needed. Support the chassis before routine `disable_pwm` and confirm when prompted. Inspect and cool the motors between short tests. Never rely on Wi-Fi, a software timeout or the IMU to catch a fall.

## Speed and tuning

`gait trot` uses the Pi default of 100%. Choose `gait trot 25` for 25%. Send `stop` and wait before changing the setting. The percentage scales the speed and yaw limits for WASD, navigation and manual goals. Explicit goal and routine requests remain limited by the selected gait. Lift, cadence, current and heat do not scale with the percentage.

| WASD profile | Straight limit | Turn limit |
| --- | ---: | ---: |
| Crawl | 0.015 m/s | 0.060 rad/s |
| Trot 25% | 0.030 m/s | 0.150 rad/s |
| Trot 50% | 0.060 m/s | 0.300 rad/s |
| Trot 75% | 0.090 m/s | 0.450 rad/s |
| Trot 100% | 0.120 m/s | 0.600 rad/s |

**Driving and turning together.** The outside feet travel farther on a curve. The ESP32 scales both requested speeds by the same factor whenever the forward and turn percentages add up to more than 100%. This keeps the turn radius and limits the outside step. At 50% through 100%, holding W+A gives the same 0.060 m/s and 0.300 rad/s curve. W or S alone keeps the original straight speed. A or D alone uses the full selected turn rate. After a pause the turn ramps up again from rest.

The `TROT` block near the top of [locomotion_settings.cpp](../QuadraLearn_ESP32/lib/Configuration/src/locomotion_settings.cpp) controls the following settings. Change one item at a time, rebuild the robot environment and restart the Pi client so it reads the new limits. Keep the 150 mm nominal height. The previous 160 mm crawl experiment hits a joint limit with these measured endpoints.

| Setting | Initial value | What it changes |
| --- | --- | --- |
| Swing and overlap | 12 and 3 frames at 20 ms | 240 ms swing, 60 ms on four feet, 600 ms full cycle. At least 6 swing frames, 3 overlap frames and at most 24 total per half cycle. |
| Foot lift | 7 mm | If knee motion is too fast on a smooth surface, try 5 mm and verify clearance. At 50% straight the simulated peak dropped from 153 to 121 degrees/s. |
| Forward and yaw ramps | 0.100 m/s² and 0.55 rad/s² | Yaw increases by up to 0.165 rad/s each 300 ms diagonal. Lower these if the first steps lurch. |
| Footprint trim | +3.5 mm forward, 0 mm left | Moves landing locations relative to the body. Check actual battery position, servo alignment, slip and stance first. Try 1 mm changes towards a repeatable lean under support. |
| Joint speed and reserve | 205 degrees/s and 3 degrees | Trot also respects the shared 240 degrees/s ceiling and the installed limits after mechanical clearances. Keep measured endpoints intact. |
| Diagonal offset | 15 mm | Bounds the projected centre of mass relative to the two support feet. This geometric test cannot establish dynamic stability. Four-foot contact retains the 25 mm margin plus 2 mm allowance. |
| IMU and feedback | 12 degrees roll/pitch error, 24 degrees tracking error for 300 ms | Zero attitude PID gains. A large tilt or persistent invalid/lagging feedback requests a checked vertical landing and fault hold where possible. Stale IMU, link loss and timing faults can hold the last targets with feet airborne. |
| Continuous movement | 45 s | At 25%, a full commanded turn takes about 42 s. Use short arcs first. The timer cannot protect a hot or stalled servo. |

If support time is too short, first reduce speed. On a harness, test 5 overlap frames at 50% or less. A longer overlap at fixed speed also lengthens the stride. Check for higher joint rates or rejected paths. Avoid widening mechanical limits to solve a timing or balance problem.

[TowerPro lists the MG996R](https://towerpro.com.tw/product/mg996r/) at 0.15 s per 60 degrees at 6 V and 0.19 s at 4.8 V. These ratings do not establish continuous performance under the robot's load. Verify current, temperature, rail voltage and motion with the actual hardware.

## Timing and checks

- The PC sends WASD via UDP port 5006 at 20 Hz. The Pi coordinator runs at 10 Hz with a 0.40 s teleop deadman. The serial worker coalesces speed updates. Gait selection goes through the acknowledged HTTP command server on port 5007, then the existing JSON UART command `locomotion/select_gait`. Example body for `POST /cmd` is `{"cmd":"select_gait","params":{"gait":"trot","percent":25}}`. The percentage stays on the Pi.
- UART uses 115200 baud, 8N1, about 11,520 bytes/s per direction. A typical 3.2 kB status takes about 280 ms on the wire and is scheduled each second. Heartbeats run every 250 ms with a 1.5 s timeout. A pause can finish the current diagonal before settling. Leave room for transmission, landing and any additional stopping distance.
- [trot_controller.cpp](../QuadraLearn_ESP32/lib/Locomotion/src/internal/trot_controller.cpp) checks the next diagonal one four-leg sample per loop while the current diagonal runs. Each checked sample includes IK, contact geometry and calibrated limits. Excess rates stretch the entire diagonal up to twice its time. An infeasible path is rejected before lift. The cursor advances only after output acknowledgement. An unfinished preview waits on four feet.
- In `status`, compare peak `loop_us` and `math_us` with the 20,000 µs output interval. Math measures the locomotion update. The loop interval includes other services. Look for ample headroom. `slowed` counts rate-stretched frames and `waits` counts output frames awaiting a preview. A few initial waits are expected. If waits keep growing at steady input or the loop approaches the interval, stop and investigate the timing before increasing speed. The existing 100 ms control gap fault remains active. Selection resets the peaks and counters.
- Odometry allows the newly planted pair to settle for 40 ms at the default trot overlap. Crawl keeps 120 ms. These are commanded contacts, so check ground slip against a measured course.

## Evidence and limits

The host simulation used the current 12 installed endpoint pairs, 150 mm height, a simulated 2 ms cooperative loop and the normal 20 ms target interval. Straight and turn tests ran separately. Values below come from the commanded body path. Physical speed, balance and heating remain unmeasured.

| Steady motion | Crawl | Full trot | Ratio |
| --- | ---: | ---: | ---: |
| Straight | 0.0122 m/s | 0.1200 m/s | 9.8× |
| Yaw magnitude | 0.0495 rad/s | 0.6000 rad/s | 12.1× |

### Turn comparison at 100%

| Commanded motion | Previous trot | Updated trot |
| --- | ---: | ---: |
| Steady turn rate | 0.180 rad/s | 0.600 rad/s |
| Heading change per 600 ms cycle | 6.2 degrees | 20.6 degrees |
| Distance between consecutive landings of one foot | 16.7–17.6 mm | 55.4–58.3 mm |
| Hip roll range per leg, peak to peak | 3.54–3.92 degrees | 11.57–12.90 degrees |
| Time to cross 360 degrees including the ramp | 35.08 s | 10.90–10.92 s |

The larger arc drives the existing inverse kinematics. Both simulated pivots stayed at least 13.93 degrees inside the installed joint limits. The highest requested joint rate during a pivot was 204.42 degrees/s, close to the 205 degrees/s cap. Keep the cap and calibrated limits in place. Test each direction separately under support and check for slip, tracking errors and heat before increasing the percentage. These times measure the commanded heading, so use a visual marker to measure the real turn.

At full straight speed the smallest simulated distance to a calibrated joint limit was 20.77 degrees. A 20 ms simulated loop also completed straight trot with extra startup waits. The hardware mock with lagging feedback produced 21 diagonal steps and 320 usable odometry samples. No simulation here models ground forces or proves that the chassis will stay upright.

From `QuadraLearn_ESP32`, run `.\test\ai_validation\ai_test_crawl.ps1 -SkipHistoricalSpeedSweep` and `.\test\ai_validation\ai_test_preparation.ps1` with the project's Windows host test dependencies. The optional switch skips only the old speed sweep that assumes a different 160 mm reach. The full sweep still exposes that difference. The PC operator and Pi connection tests are in `tests/pc/test_operator.py` and `tests/rpi/test_gait_path.py`.

To measure the result, time a marked straight segment after ramp-up and a complete turn from the same heading. Compare crawl and trot on the same surface with the same battery and payload. Use the highest setting that stays repeatable, cool and controlled. Keep crawl available for the expo.
