# Obstacle Memory Wi-Fi Point Cloud Test Guide

Quick setup and verification guide for streaming `ObstacleMemory` point clouds over Wi-Fi UDP from the **Raspberry Pi 3A+** to a **PC** live Matplotlib plot.

---

## 1. Files to Copy (RPi vs PC)

You can run directly from the repository or copy each device's files into a **single flat folder** on that device (no extra package setup required).

### Raspberry Pi 3A+ (4 files)
Copy into one folder on the RPi (e.g., `~/obstacle_mem_test/`):
- `rpi/point_memory/obstacle_memory.py`
- `rpi/point_memory/types.py`
- `rpi/rpi_pc_comm/rpi_wifi_sender.py`
- `rpi/rpi_main.py`

> **Note:** Do not modify `obstacle_memory.py` or `types.py`. `rpi_main.py` automatically handles both the repo layout and flat-folder execution.

### PC (3 files)
Copy into one folder on the PC (e.g., `pc_viz/`):
- `pc/visualize_points.py`
- `pc/pc_wifi_receiver.py`
- `pc/pc_main.py`

---

## 2. RPi Environment

Activate the RPi virtual environment before running `rpi_main.py`:

```bash
source ~/aruco_project/aruco_env/bin/activate
```

- **RPi dependencies:** Python standard library + `numpy` (do **not** install or import `matplotlib` on the RPi).
- **PC dependencies:** Python standard library + `numpy` + `matplotlib`.

---

## 3. PC Network & Firewall Setup

Make sure the RPi and PC are on the **same Wi-Fi network**.

1. **Find the PC's Wi-Fi IPv4 address** (`<PC_IP>`):
   - **Windows:**
     ```cmd
     ipconfig
     ```
     Look under your **Wireless LAN adapter Wi-Fi** section for `IPv4 Address`.
   - **Linux / macOS:**
     ```bash
     ifconfig
     ```
     (or `ip -4 addr` on Linux).

2. **Allow Python through the PC firewall on UDP port `5005`:**
   - **Windows:** When Windows Defender Firewall prompts on first run, allow access for Python (Private/Public networks as appropriate), or add an **Inbound Rule** allowing **UDP** port **`5005`**.
   - **Linux (`ufw`):** `sudo ufw allow 5005/udp`

---

## 4. Test 1 — Mock Dry Run & Fault Tolerance

1. **Start the PC visualizer** (from the PC flat folder):
   ```bash
   python pc_main.py --port 5005 --max-range 0.8
   ```
   *(From repo root: `python pc/pc_main.py --port 5005 --max-range 0.8`)*

2. **Start the RPi mock sender** (on RPi, with `aruco_env` activated, replacing `<PC_IP>`):
   ```bash
   python rpi_main.py --pc-ip <PC_IP> --port 5005 --hz 10 --mock
   ```
   *(From repo root: `python rpi/rpi_main.py --pc-ip <PC_IP> --port 5005 --hz 10 --mock`)*

3. **Verify visualization:**
   - The PC window displays a fixed robot-centered 2D grid (`-0.8` to `+0.8` m) with the black robot marker at `(0, 0)` facing up (`+x` forward / up, `+y` left).
   - Red boundary points (`TAG_BOUNDARY = 1`) sweep smoothly across the grid.

4. **Verify fault tolerance:**
   - Close the PC plot window (`pc_main.py`) while leaving `rpi_main.py` running. `rpi_main.py` must keep running without crashing or blocking.
   - Re-run `python pc_main.py --port 5005 --max-range 0.8`. Live plotting must resume immediately without restarting `rpi_main.py`.

Press `Ctrl+C` on the RPi when done.

---

## 5. Test 2 — Real Camera Interface Hook & ~4.5 s Decay

1. **Plug in the Camera Interface in `rpi_main.py`:**
   - Open `rpi_main.py` and locate `get_camera_points(t_now: float) -> np.ndarray | None`.
   - Initialize your Camera Interface once before the loop (or inside `run()`/`main()`), and update `get_camera_points(t_now)` to return the latest non-blocking `(M, 4)` `float64` array `[x, y, tag, t]` (body frame `x` forward [m], `y` left [m], `tag = 1`, `t` timestamp [s]), or `None` if no new frame is available.
   - **Clock check:** `rpi_main.py` uses `time.monotonic()`. If your Camera Interface stamps column 3 (`t`) with wall-clock `time.time()` instead of `time.monotonic()`, set `stamp_on_arrival=True` at the marked `adapt_camera_points(...)` call in `rpi_main.py` so frames are stamped with `t_now` on arrival.

2. **Run live without `--mock`:**
   - Keep `pc_main.py` running on the PC.
   - On the RPi:
     ```bash
     python rpi_main.py --pc-ip <PC_IP> --port 5005 --hz 10
     ```

3. **Verify geometry & decay:**
   - Place red floor tape in front of and to the left/right of the robot and verify the red dots on the PC plot match physical distances and directions (up = forward, left = left, right = right).
   - Remove or cover the red tape and confirm the stored red boundary points remain visible briefly and then **decay/disappear after ~4.5 s** (`ObstacleMemoryConfig.t_decay_s = 4.5`).
