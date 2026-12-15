# QuadraLearn Phase 1

Use the working ESP32 firmware and the updated Pi and PC packages together. No firmware upload is needed. Restart both Python programs after updating. Use one instance of each. The Pi owns the camera and GPIO UART.

## Two terminals

In the existing Pi virtual environment run

```sh
cd ~/aruco_project/QuadraLearn_RPi
python3 -m rpi.main --esp32-port /dev/serial0 --enable-luna --enable-odometry --pc-ip 172.20.10.10
```

On the PC run

```powershell
Set-Location 'C:\Users\lucas\Desktop\Semester-project-3\QuadraLearn_PC'
python -m pc.main --operator --max-range 2.0
```

These addresses match the expo network at setup. If they change, supply the PC IPv4 with `--pc-ip` on the Pi and the Pi IPv4 with `--rpi-ip` on the PC. The PC defaults to `172.20.10.7`. Commands use HTTP 5007, the map uses UDP 5005 and WASD uses UDP 5006. The operator also requests a copy of the map over HTTP after 0.9 seconds without UDP. Keep the console running on a trusted network.

## Operator checks

Use a clear level test area, a catch harness, an observer and an independent servo power cutoff. Keep spectators away. A stop command can still finish a step and leave servo power on. Check measured stopping distance before a public run.

1. Enter `status`. Expect idle, Start off, `dry=False`, a healthy IMU, camera and Luna. The Pi requests 100% trot without arming. Odometry can wait until floor confirmation. If the board was left armed, send `stop` and wait, then `gait trot`.
2. While stationary, put the red tape and a marker in view. Check red pixel count, tape point count and marker ID. The goal uses DICT_4X4_50, a 47 mm black square and any marker ID. Move the marker left and right and confirm the green star appears on the matching side. Check a soft obstacle against the blue points. If anything is missing or reversed, leave the robot stationary.
3. For the first supervised run use `gait trot 50` if space is limited. Send `prepare` with the chassis supported and the legs clear. Wait for the reply. Place all feet on level ground, then enter `floor`. Confirm `odom=True` with `status`.
4. Send `start phase1` once. If Start was already armed, `auto phase1` also works. The first 3.2 second scan starts when sensors and the pan are ready. Send `stop` to end the trial. Wait for it to finish before changing gait.
5. For full speed select `gait trot`. For the original gait use `gait crawl`. After either, use `start phase1` for search, or `start` followed by `teleop`, `goal` or `demo`. Use `help` for options. `pause` cancels the task and keeps Start active. Zero velocity, a completed task and a pause keep gait selection locked until `stop`.

## What to expect

- The robot brakes for points in its path. It pauses, pivots about 55 degrees toward greater clearance (left on ties), then scans again. If blocked it repeats in the same direction. A point inside the turning footprint stops the pivot.
- Two distinct frames with the same marker ID trigger approach. The robot aligns, advances and slows near the target. `Goal reached` uses 43.5 cm from the body centre, about 22.5 cm from the front. `Goal blocked` ends the task without crossing detected tape or trying to drive through an obstacle. Check the actual distance on the floor. These are commanded targets.
- Red points indicate tape, blue triangles indicate LiDAR hits and the green star indicates the goal. Faded marks are past observations, moved using odometry and kept up to seven seconds. The map is robot-centred. It can drift if the feet slip. The orange box shows the hard-stop area. A frozen map warns of missing telemetry.
- A missed sensor update beyond its freshness limit requests zero motion. A short gap causes a new scan. Persistent loss for 2.5 seconds, a failed sweep, no measured progress or a lost PC monitor causes a fault stop. The PC timeout applies to searches started from the updated operator. A disconnected PC cannot send an immediate stop. Use the independent cutoff when needed.
- Read messages in both terminals. `status` compares requested and applied ESP32 motion with odometry and the current sensor ages. If commanded speed is high but the measured position is stationary, check foot contact and odometry. If command and applied speeds differ, check the board faults and walking state. After correcting the cause, send `stop` before restarting. For a lost UART or camera startup failure, restart the Pi program once the connection is restored.

## Adjustments and verification

In `QuadraLearn_RPi/rpi/config.py`, `RobotConfig` selects the gait, percentage and timeouts. `default_navigation_config()` sets the scan, braking, alignment and distances. Distances for stop, resume and hard stop are measured from the front edge. The current thresholds are 20, 30 and 15 cm respectively. Braking may stop the robot earlier. `CameraConfig` has the mount and tape settings. Keep the existing ESP32 calibration.

The automated tests use simulated sensors, real Python HTTP and UDP sockets on loopback, a simulated UART and generated camera frames. Hardware timing, actual traction, lighting and obstacle detection still need an on-floor test. Do not rely on detection of transparent, low or reflective objects.
