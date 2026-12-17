# QuadraLearn · Phase 2 field guide

## Set up the floor first

1. Measure the inside edges of the tape. Defaults are 1.50 m along the starting heading and 1.50 m across. Keep the centre clear for the robot.
2. Place the **centre of the chassis** over the centre of the rectangle, 75 cm from each tape edge. Face the nose squarely towards one side. The first valid pose defines the origin and heading. No compass alignment or odometry reset is needed.
3. Leave 50 cm clear between obstacles and on the routes you want the robot to use. For the first run, leave the first 50 cm in front of the Luna clear. Keep the flat paper marker in an accessible area with room to approach from at least one side. Avoid a pocket between a plate and the tape.
4. Start from the measured position **every time you start a new Phase 2 task**, including after pause. Do not pick up a running robot and expect the old pose to remain valid. End the task first.

## Transfer the update

The update archive contains only changed project files. Save any recent edits to the Pi separately, especially old Phase 2 settings. Several old controls for alignment and retries no longer apply. The rollback archive restores the overwritten Desktop files as they were before this change. It leaves the new map preview and two new tests in place. Keep your Pi backup separately because the Pi may have different settings.

- On Windows, merge the update into the project or use the prepared project copy directly. Close and reopen the PC program after changing files.
- In WinSCP, connect as `milena` and open `/home/milena/aruco_project/QuadraLearn_RPi/`. With the Pi process stopped, back up its existing `rpi` folder. Merge the update's `QuadraLearn_RPi/rpi/` into it, keeping the other Pi files. Do not create `rpi/rpi`. Transfer all changed modules together. Restart the Pi program.
- For the slower physical sweep, build and upload the **robot** environment from `QuadraLearn_ESP32` when the ESP32 is available. The project default is a separate feedback capture build. Disconnect servo power for flashing. The requested pan remains 180 degrees, 2 seconds each way, 4 seconds for a complete return. This hardware setting affects both phases. Pulse calibration and locomotion are unchanged. Without a flash the old sweep speed remains in effect.

```powershell
pio run -e robot -t upload
```

## Two terminals

In the existing `quadralearn_env` on the Pi, use the PC's current IPv4 address in place of the previous address if needed.

```sh
cd ~/aruco_project/QuadraLearn_RPi
python3 -m rpi.main --esp32-port /dev/serial0 --enable-luna --enable-odometry --pc-ip 172.20.10.10
```

In Windows PowerShell, open the updated `QuadraLearn_PC` folder and run the following command. Add `--rpi-ip` followed by the Pi's address if it has changed.

```powershell
python -m pc.main --operator --max-range 2.0
```

Use the PC operator prompt one command at a time. Keep this window open for the operator heartbeat.

| Command | When to use it |
| --- | --- |
| `status` | Check the connection, gait, floor odometry, camera and error messages. |
| `stop` | End the task and disarm Start. Wait for confirmation before changing gait. The final step can finish and the servos may stay powered. |
| `gait trot 75` | Recommended first trial. Use `gait trot 100` for full speed. |
| `prepare` | With the chassis supported and the legs clear. |
| `floor` | Once standing at the surveyed start position. Check `status` again. |
| `start phase2` | Arm and search. Allow 4.2 seconds for the initial sweep once sensors are ready. |
| `pause` | End the current task and stay armed. Reposition at centre before a new search. |
| `auto phase2` | Start a new search when already armed and idle. |
| `start phase1` | Original fallback after STOP and the normal preparation and floor checks. |
| `help` | List the remaining commands. |

## Read the map

The robot stays at the origin pointing up. The arena rotates and translates with the other map layers. The Pi sends a complete replacement in each frame, including over the HTTP fallback. The overlay appears during Phase 2.

| Colour | Meaning |
| --- | --- |
| Grey-blue | Floor still to explore |
| Green shading | Estimated coverage based on nearby travel and the visible floor in front of the camera |
| Purple | Cell containing one or more confirmed LiDAR points |
| Amber | Current steering target, which can be the next waypoint of a longer route |
| Red outline and dots | Known perimeter and recent tape observations |
| Blue triangles and teal lines | Confirmed obstacle samples and fitted surfaces |
| Green star | Live or remembered marker |

![Example arena layer from a simulated sweep](phase2_example.png)

A coloured cell estimates coverage. It cannot certify that a marker was visible. The dashed box is the basic forward clearance. The controller also considers the next part of a moving step or turn. Coverage persists for the run, and the robot revisits areas until it finds the marker. Confirmed tape strips correct the estimated position on the measured axis. Old tape dots fade out after two seconds while the rectangle persists.

## Tune one thing at a time

Edit `QuadraLearn_RPi/rpi/navigation/phase2_settings.py` on the Pi and restart the process. Distances use metres. Each field includes an explanation.

| Setting | Default | Effect |
| --- | --- | --- |
| `arena_length_m`, `arena_width_m` | 1.50 each | Inside tape dimensions along the starting heading and across. |
| `cell_m` | 0.15 | Coverage resolution. The default display is 10 by 10 cells. |
| `goal_radius_m` | 0.15 | Horizontal lens-to-marker radius. No final heading or centring condition. |
| `odom_scale` | 1.0 | Multiplier on measured travel only. Leave unchanged until tested with trot. |
| `lidar_priority_m` | 0.50 | From the sensor face. Farther hits influence route choice. Nearby hits also constrain motion. A 30 cm threshold leaves little useful range above the configured 20 cm sensor minimum. |
| `obstacle_memory_s` | 120 | Maximum age since a confirming return. Repeated clear sweeps remove bad hits sooner. |
| `padding_m` | 0.035 | Extra space on each side of the 27 cm footprint. Straight travel checks 34 cm. A pivot checks the rotating corners with half this extra side margin. |
| `front_clearance_m` | 0.045 | Extra space ahead of the nose, plus expected travel while stopping. |
| `boundary_clearance_m` | 0.020 | Additional separation from the known perimeter. |
| `brake_s` | 1.15 | Travel allowance for reaction and landing. Measure real stopping distance before reducing this. |
| `scan_s` | 4.2 | Initial sensor check. Changing this does not change servo speed. |
| `progress_window_s` | 3.0 | Weak measured progress prompts a heading change. Zero disables this check. |
| `goal_memory_s` | 40 | How long to pursue a remembered goal before going back to exploration. |
| `lidar_line_points`, `lidar_line_span_m` | 3, 0.035 | Required points and span for a face. Increasing these can lose small plates. |
| `lidar_edge_passes`, `lidar_miss_passes` | 2, 3 | Passes to accept a thin edge and clear passes to remove a return. |

The straight and pivot commands use the selected gait percentage. During a trot curve, forward and yaw share the available stride. With a selection of at least 50%, commanded forward stays at or above 50% while walking. A pivot has zero forward command. Actual ESP32 motion ramps between commands.

## First physical checks

Start with a clearly visible marker and an empty arena. Add a single broad MDF plate once the marker approach works. Watch the taped outline and the robot at the same time. Keep STOP and an independent power cutoff available. If tape observations systematically disagree with the outline, check starting pose, dimensions and trot travel. A 6 mm edge can fall between rays and a near object can be below the useful range.

### Measure trot travel before placing obstacles

A replay with a side-on plate showed why this matters. When odometry reported 30 cm for 50 cm of actual travel, a corner clipped the plate in a turn even with tape correction. Correcting the scale cleared it in that simulation. The old crawl measurement does not establish a trot calibration.

1. Use a straight, open strip of the same floor with room to stop. After gait selection, preparation and floor confirmation, send `start` and check `status`. Record odometry X and Y in metres. Mark the chassis centre on the floor.
2. Enter `teleop`, hold W for a short straight walk, release it and wait for the landing. Press Enter to return. Read `status` again, record X and Y, then send `stop`. Measure how far the chassis centre went. A run around 50 cm works well.
3. For a straight walk along one odometry axis, use the absolute change on that axis. If both X and Y change, the reported distance is the square root of the sum of the two squared changes. Use the same units for both distances.
4. Divide actual distance by reported distance. For example, 50 cm physical and 40 cm reported gives `odom_scale = 1.25`. Repeat and check consistency before editing the Pi setting. If odometry reads zero or differs wildly between runs, check `status` and floor contact first. Restart the Pi program after an edit.
5. For the first autonomous check use the centre start with only paper 55 to 60 cm straight ahead of the chassis centre. Measure the final horizontal distance from the lens to the centre of the printed marker. Then test one plate with a broad face towards the robot. Keep a clear approach to the paper.

Short camera, IMU and floor odometry interruptions hold movement until feedback returns. A blocked route, lost goal, small alignment error or weak travel leaves the search active. Operator link loss, a real ESP32 fault, odometry reset or persistent LiDAR loss still require intervention. A blocked robot may wait for a new sweep. No coverage or boundary guarantee is possible with missed tape, pose drift or a blind spot.

## Repeat the offline checks

From the repository root in PowerShell, with the existing Python dependencies and OpenCV ArUco available, run

```powershell
$env:PYTHONPATH="QuadraLearn_RPi;QuadraLearn_PC"
python -m unittest discover -s tests/rpi
python -m unittest discover -s tests/pc
```

The tests use synthetic observations, simulated motion, real loopback UDP and HTTP and virtual serial data. They do not measure actual Pi load, stopping distance, floor traction or sweep calibration.
