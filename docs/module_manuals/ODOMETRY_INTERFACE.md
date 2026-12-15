# Odometry interface

*Reference for ESP32 firmware callers and upper modules*

Use this guide to integrate, configure, and call the standalone **Odometry** library (`Odometry/`) and interpret its pose snapshots and status codes. Odometry is push-based and hardware-agnostic: the calling firmware loop gathers IMU angles, runs Forward Kinematics (FK) externally, reads leg contact states and transition counters from Locomotion, and pushes those inputs into Odometry on every tick. Odometry never reads hardware registers, external drivers, or a system clock.

**Typical sequence:** `init_odometry` → `reset_odometry` → repeat every control tick (`update_odometry` → `get_pose_snapshot`) → re-call `reset_odometry` at the start of each new task.

---

## Functions

### 1. `init_odometry` — validate and store tuning parameters

```c
OdometryStatus init_odometry(OdometryConfig config);
```

| Item | Agreed contract |
| :--- | :--- |
| **Inputs** | `OdometryConfig` containing all 6 tuning constants (`foot_pos_variance_m2`, `imu_yaw_process_noise_rad2`, `yaw_variance_floor_rad2`, `min_stance_spread`, `slip_residual_threshold_m`, `slip_variance_inflation`). All values must be finite and within their required bounds (see [OdometryConfig](#odometryconfig--tuning-parameters)). |
| **When allowed** | Must succeed before calling `reset_odometry` or `update_odometry`. May be called again later to reconfigure tuning constants. |
| **Effect** | Stores `config`, marks the library initialized, clears the reset flag (`is_reset = false`), zeroes `latest_pose`, clears all floor anchors, and zeroes internal yaw filter state. A fresh `reset_odometry` call is required before `update_odometry` can run. |
| **Return value** | `OK` when accepted; `INVALID_INPUT` if any field is `NaN`, `Inf`, or out of bounds. |
| **On rejection** | Aborts immediately; previously stored configuration, `PoseSnapshot`, anchors, and yaw filter state remain completely untouched. |

---

### 2. `reset_odometry` — zero the local frame and anchor grounded feet

```c
OdometryStatus reset_odometry(OdometryInput input);
```

| Item | Agreed contract |
| :--- | :--- |
| **Inputs** | `OdometryInput`: initial IMU orientation (`roll_rad`, `pitch_rad`, `yaw_rad`), 4 body-relative foot vectors `foot_pos_body[4]` from external FK, 4 leg states `leg_state[4]` (`STANCE` or `SWING`), 4 `transition_count[4]` values, and monotonic `timestamp_s`. |
| **When allowed** | After a valid `init_odometry`. Call once the robot is placed on the flat floor (for example, after Locomotion's `confirm_on_floor`) and at the beginning of each new task. |
| **Effect** | Re-zeros the local Odometry frame `O`: sets `x = 0`, `y = 0`, `yaw = 0`, keeps the measured `roll` and `pitch`, and computes initial chassis height `z` as the mean of `-L_f_i.z` across all `STANCE` legs (`0.0` if no legs are in `STANCE`). Resets yaw variance `P = yaw_variance_floor_rad2`, stores baseline `prev_imu_yaw` and `prev_transition_count`, clears old anchors, anchors every `STANCE` leg at `p_B,0 + R_tilt(roll_0, pitch_0) * B_f_i`, and updates the published `PoseSnapshot`. |
| **Return value** | `OK` when accepted; `NOT_INITIALIZED` if `init_odometry` has not succeeded; `INVALID_INPUT` if any floating-point input is `NaN`/`Inf` or any `leg_state[i]` is not `STANCE` or `SWING`. |
| **On rejection** | Aborts immediately; existing `PoseSnapshot` and all internal state remain untouched. |
| **Zero-jump rule** | Calling `reset_odometry` with non-zero initial IMU yaw, non-zero roll/pitch, and non-zero `transition_count` establishes exact baselines so Tick 1 with unchanged inputs produces zero pose jump. If fewer than 2 legs are in `STANCE` at reset, `reset_odometry` still succeeds (`OK`), and subsequent `update_odometry` ticks return `INSUFFICIENT_STANCE_LEGS` until at least 2 legs have valid anchors. |

---

### 3. `update_odometry` — run one legged-inertial odometry tick

```c
OdometryStatus update_odometry(OdometryInput input);
```

| Item | Agreed contract |
| :--- | :--- |
| **Inputs** | `OdometryInput` for the current tick: latest IMU angles, external FK `foot_pos_body[4]`, Locomotion `leg_state[4]` and `transition_count[4]`, and caller-supplied `timestamp_s`. |
| **When allowed** | After both `init_odometry` and `reset_odometry` have succeeded. |
| **Effect** | Executes one full estimation tick: (1) deletes anchors for `SWING` legs and invalidates anchors for `STANCE` legs whose `transition_count[i]` changed since the previous tick (catching missed lift-and-land cycles); (2) builds `R_tilt(roll, pitch)` and levels active stance foot vectors; (3) runs the 1D Kalman yaw filter combining IMU yaw delta with 2D centroid leg yaw (skipping leg correction when stance spread `M < min_stance_spread` or when innovation exceeds 3 sigma, and clamping variance `P >= yaw_variance_floor_rad2`); (4) solves 3D body position `[x, y, z]` using per-foot proposals, consensus reference (coordinate-wise median for `N >= 3`, previous body position for `N = 2`), and per-tick slip variance inflation; (5) anchors newly landed or re-landed `STANCE` legs at the solved pose and updates `prev_transition_count`; (6) stores the updated `PoseSnapshot`. Does **not** return the snapshot directly — call `get_pose_snapshot()`. |
| **Return value** | `OK`, `NOT_INITIALIZED`, `INVALID_INPUT`, or `INSUFFICIENT_STANCE_LEGS`. |
| **On `NOT_INITIALIZED` or `INVALID_INPUT`** | Aborts immediately; `PoseSnapshot`, anchors, `prev_transition_count`, and yaw filter state remain completely untouched. |
| **On `INSUFFICIENT_STANCE_LEGS`** | Occurs when fewer than `N = 2` legs have pre-existing valid stance anchors on this tick (newly landed or re-landed legs are excluded until anchored at tick end). Freezes `PoseSnapshot` (`x, y, z, roll, pitch, yaw, timestamp_s`) and yaw variance `P`; **still** deletes anchors for `SWING`/re-landed legs; **still** anchors newly landed `STANCE` legs using the frozen pose and current IMU tilt; and **still** updates `prev_imu_yaw` and `prev_transition_count`. Estimation resumes automatically (`OK`) on the first subsequent tick with `>= 2` anchored stance legs. |

---

### 4. `get_pose_snapshot` — read the latest valid 3D pose

```c
PoseSnapshot get_pose_snapshot(void);
```

| Item | Agreed contract |
| :--- | :--- |
| **Inputs / allowed** | No parameters. Safe to call at any time, including before initialization, after a rejected call, or during an `INSUFFICIENT_STANCE_LEGS` freeze. |
| **Effect** | Side-effect-free value read. Does not mutate internal state, trigger estimation, or clear any counters. |
| **Return value** | Copy of the latest valid `PoseSnapshot` (`x, y, z, roll, pitch, yaw, timestamp_s`). Returns all zeros before the first successful `reset_odometry` (and immediately after a re-`init_odometry` before the next `reset_odometry`). |
| **Reading rule** | Supports multi-consumer reading: downstream modules (Obstacle Memory, Goal Approach, System Coordinator) running at different rates can read cumulative pose snapshots independently without interfering with each other. Odometry never resets a shared displacement counter on read; consumers compute planar deltas downstream on the Raspberry Pi from their previous and current snapshots. |

---

## Data contracts — types, units, and validation

All public types are exposed through `#include "odometry.h"` (via `odometry_types.h` and `math_transforms/math_transforms.h`).

### Coordinate frames, units, and leg indexing

| Convention | Contract |
| :--- | :--- |
| **Units** | Strictly SI: meters (`m`), radians (`rad`), seconds (`s`). |
| **Axes & angles** | Right-handed frames: `+X` forward, `+Y` left, `+Z` up; right-hand rule for roll (`phi`), pitch (`theta`), and yaw (`psi`). |
| **Odometry frame (`O`)** | Fixed to the floor at `reset_odometry()`: origin `[0, 0, 0]` lies on the floor directly beneath the starting chassis center (`z = 0`), `+Z` points opposite gravity, and `+X` aligns with initial heading (`yaw = 0`). |
| **Robot body frame (`B`)** | Attached to the geometric center of the chassis; moves and tilts with the robot. External FK foot vectors `foot_pos_body[4]` must be expressed in this frame (for a standing robot, `foot_pos_body[i].z` is negative). |
| **Gravity-leveled frame (`L`)** | Centered at the body origin, rotated by current `yaw`, leveled parallel to the floor (`roll = 0, pitch = 0`). Used internally for foot leveling. |
| **Leg indexing (`ODOM_NUM_LEGS = 4`)** | Use `LegIndex`: `LEG_FL = 0` (front-left), `LEG_FR = 1` (front-right), `LEG_RL = 2` (rear-left), `LEG_RR = 3` (rear-right). Use the same index ordering across `foot_pos_body`, `leg_state`, and `transition_count`. |

### `OdometryConfig` — tuning parameters

| Field | Units | Validation rule | Purpose & tuning guidance |
| :--- | :--- | :--- | :--- |
| `foot_pos_variance_m2` | m² | Finite, `> 0.0` | Baseline foot-tip position variance (`σ_foot²`, reflecting servo backlash and encoder/potentiometer jitter). Scales leg-yaw noise `R_leg` and forms the baseline weight for position fusion (typical bench start: `1.0e-4`, i.e. 1 cm std dev). |
| `imu_yaw_process_noise_rad2` | rad² | Finite, `>= 0.0` | Per-tick IMU heading drift variance (`Q_yaw`). Higher values increase leg-yaw trust relative to the IMU; `0.0` is valid (typical bench start: `1.0e-4`). |
| `yaw_variance_floor_rad2` | rad² | Finite, `> 0.0` | Minimum allowed yaw variance (`P_min_floor`). Prevents filter overconfidence from reusing the same floor anchors across consecutive ticks (typical bench start: `1.0e-5`). |
| `min_stance_spread` | m² | Finite, `> 0.0` | Minimum 2D stance spread (`M_min`) required to trust leg-computed yaw; if `M < min_stance_spread`, leg yaw correction is skipped for that tick (typical bench start: `1.0e-3`). |
| `slip_residual_threshold_m` | m | Finite, `> 0.0` | Euclidean 3D residual threshold (`e_slip_max`) above which a stance foot is treated as slipping (typical start: `0.015`–`0.020` m). |
| `slip_variance_inflation` | multiplier | Finite, `>= 1.0` | Variance multiplier applied to `foot_pos_variance_m2` when a foot exceeds `slip_residual_threshold_m` (recommended `>= 100.0`, e.g. `1.0e4`–`1.0e6`). Resets fresh every tick. |

### `OdometryInput` — per-tick inputs

| Field | Type | Source & units | Validation rule |
| :--- | :--- | :--- | :--- |
| `imu` | `ImuReading` (`roll_rad`, `pitch_rad`, `yaw_rad`) | IMU Interface; gravity-relative roll/pitch and onboard-fused yaw in radians. | All 3 fields must be finite (`isfinite`). |
| `foot_pos_body[4]` | `Vec3` (`x`, `y`, `z`) | External Forward Kinematics (Motor Reading joint angles); 3D foot positions in Body frame `B`, in meters. | All 12 coordinates must be finite. |
| `leg_state[4]` | `LegContactState` (`STANCE = 0`, `SWING = 1`) | Locomotion status; current stance/swing phase per leg. | Each element must be `STANCE` or `SWING`. |
| `transition_count[4]` | `uint32_t` | Locomotion status; per-leg counter incremented on contact state transitions (reveals missed lift-and-land cycles between ticks; unsigned wraparound is handled safely via `!=`). | Any `uint32_t` value is valid. |
| `timestamp_s` | `double` | Caller's global monotonic clock in seconds (`t_now`). | Must be finite. |

### `PoseSnapshot` — pose output contents

| Field | Units | Frame & measurement ownership |
| :--- | :--- | :--- |
| `x`, `y`, `z` | m | 3D chassis center position in Odometry frame `O` (`z = 0` is the floor plane beneath the reset pose). Owned by Odometry via grounded-foot FK anchor fusion with slip rejection. |
| `roll`, `pitch` | rad | Gravity-relative body tilt passed directly from `input.imu.roll_rad` and `input.imu.pitch_rad`. Owned by the IMU Interface (never re-fused from legs). |
| `yaw` | rad | Fused heading relative to initial heading (`0.0` at reset), wrapped into `[-π, +π]`. Owned by Odometry's 1D Kalman filter (IMU primary, grounded legs secondary). |
| `timestamp_s` | s | Caller timestamp echoed from the most recent accepted `reset_odometry` or `OK` `update_odometry` tick. |

### `OdometryStatus` — return codes and caller actions

| Code | Value | Meaning | Internal state effect | Recommended caller action |
| :--- | :---: | :--- | :--- | :--- |
| `OK` | `0` | Operation succeeded. | Updated normally. | Call `get_pose_snapshot()` and publish/forward pose. |
| `NOT_INITIALIZED` | `1` | `reset_odometry` called before valid `init_odometry`, or `update_odometry` called before valid `reset_odometry`. | Untouched. | Run `init_odometry` and/or `reset_odometry` first. |
| `INVALID_INPUT` | `2` | `NaN`/`Inf` in config or input, out-of-range tuning constant, or invalid `LegContactState` enum value. | Untouched. | Discard bad sensor sample or fix config; continue using last valid snapshot or raise a sensor fault. |
| `INSUFFICIENT_STANCE_LEGS` | `3` | Fewer than 2 legs have pre-existing valid stance anchors on this tick. | Pose & yaw variance frozen; lifted anchors deleted; newly landed legs anchored at frozen pose; `prev_imu_yaw` and `prev_transition_count` updated. | Continue ticking normally; Odometry recovers automatically once `>= 2` anchored stance legs are present. |

---

## Integration — including, building, and calling the library

### Include and build contract

- **Public header:** Application code includes **only** `#include "odometry.h"` (with `Odometry/` on the include path). Do not include internal submodule headers (`anchor_manager.h`, `yaw_estimator.h`, `position_estimator.h`) directly from application code.
- **Translation units to compile (5 `.cpp` files):**
  - `Odometry/odometry.cpp`
  - `Odometry/math_transforms/math_transforms.cpp`
  - `Odometry/anchor_manager/anchor_manager.cpp`
  - `Odometry/yaw_estimator/yaw_estimator.cpp`
  - `Odometry/position_estimator/position_estimator.cpp`
- **Strict C syntax in `.cpp` files:** All `.cpp` and `.h` files use strict C syntax (plain structs, enums, pointers, free functions, and standard C headers only), with `#ifdef __cplusplus extern "C" { #endif` guards in headers. They compile cleanly without warnings under both C++ compilers (e.g. ESP32-S3 PlatformIO `g++`, MSVC `/TP`) and C compilers (e.g. MSVC `/TC`, `gcc -x c`).

### Minimal usage example (C syntax)

```c
#include "odometry.h"
#include <stdio.h>
#include <string.h>

static void fill_example_input(OdometryInput* in,
                               double roll_rad,
                               double pitch_rad,
                               double yaw_rad,
                               double body_dx,
                               double timestamp_s)
{
    int i;
    memset(in, 0, sizeof(*in));

    in->imu.roll_rad = roll_rad;
    in->imu.pitch_rad = pitch_rad;
    in->imu.yaw_rad = yaw_rad;

    /* Body-relative foot positions from external Forward Kinematics (meters) */
    in->foot_pos_body[LEG_FL] = vec3_make( 0.20 - body_dx,  0.15, -0.25);
    in->foot_pos_body[LEG_FR] = vec3_make( 0.20 - body_dx, -0.15, -0.25);
    in->foot_pos_body[LEG_RL] = vec3_make(-0.20 - body_dx,  0.15, -0.25);
    in->foot_pos_body[LEG_RR] = vec3_make(-0.20 - body_dx, -0.15, -0.25);

    for (i = 0; i < NUM_LEGS; ++i) {
        in->leg_state[i] = STANCE;
        in->transition_count[i] = 0U;
    }
    in->timestamp_s = timestamp_s;
}

int main(void)
{
    OdometryConfig cfg;
    OdometryInput input;
    OdometryStatus status;
    PoseSnapshot pose;

    /* 1. Initialize once at startup */
    cfg.foot_pos_variance_m2 = 1.0e-4;
    cfg.imu_yaw_process_noise_rad2 = 1.0e-4;
    cfg.yaw_variance_floor_rad2 = 1.0e-5;
    cfg.min_stance_spread = 1.0e-3;
    cfg.slip_residual_threshold_m = 0.02;
    cfg.slip_variance_inflation = 1.0e4;

    status = init_odometry(cfg);
    if (status != OK) {
        return 1;
    }

    /* 2. Reset once the robot is standing on the floor (e.g. after confirm_on_floor) */
    fill_example_input(&input, 0.0, 0.0, 1.20, 0.0, 10.00);
    status = reset_odometry(input);
    if (status != OK) {
        return 1;
    }

    /* 3. Push fresh IMU + FK + Locomotion data on every firmware tick */
    fill_example_input(&input, 0.0, 0.0, 1.20, 0.02, 10.02);
    status = update_odometry(input);
    if (status == OK) {
        pose = get_pose_snapshot();
        printf("pose: x=%.4f y=%.4f z=%.4f yaw=%.4f t=%.2f\n",
               pose.x, pose.y, pose.z, pose.yaw, pose.timestamp_s);
    } else if (status == INSUFFICIENT_STANCE_LEGS) {
        /* Pose is frozen while newly landed feet anchor; keep ticking */
        pose = get_pose_snapshot();
        (void)pose;
    } else {
        /* NOT_INITIALIZED or INVALID_INPUT: state untouched */
        return 1;
    }

    return 0;
}
```

### Pairing with the Locomotion interface

| Firmware event | Odometry action |
| :--- | :--- |
| **System boot** | Call `init_odometry(cfg)` once with tuned constants. |
| **After `confirm_on_floor` (or start of any new task)** | Gather initial IMU angles, external FK foot vectors, and Locomotion's per-leg `STANCE`/`SWING` + `transition_count` from `get_status`, then call `reset_odometry(input)`. |
| **Every control tick** | Read latest IMU angles, compute 4 foot vectors via external FK, copy Locomotion's per-leg `STANCE`/`SWING` + `transition_count` (never reset these counters on read), stamp `timestamp_s`, call `update_odometry(input)`, then read `get_pose_snapshot()`. |
| **After `disable_pwm` or lifting the robot** | Stop trusting accumulated displacement; call `reset_odometry(input)` again once preparation and `confirm_on_floor` complete. |

### Important rules and scope boundaries

- **Single global instance:** Odometry stores one internal state instance (`g_odom`). Call all four functions from a single deterministic control task, or protect cross-task calls (such as telemetry reads via `get_pose_snapshot`) with external synchronization.
- **Explicitly out of scope (not implemented in this library):**
  - Forward Kinematics (computed externally before calling Odometry; Odometry requires no link lengths or hip offsets).
  - Stationary 4-foot-grounded pause check (ZUPT / `all_feet_planted_idle`).
  - `compute_planar_delta()` helper (computed by downstream consumers on the Raspberry Pi).
  - IMU angular rates (`omega_x`, `omega_y`, `omega_z`).
  - `JUST_LANDED` / `JUST_LIFTED` input enums (transitions are detected internally from `leg_state` and `transition_count`).
  - Sensor freshness/timestamp timeout checks and magnetic disturbance jump guards (handled upstream by System Coordinator / State Machine / Motion Gate).

### Running the native unit tests

A standalone native test suite lives under `tests/odometry/` (23 unit and scenario tests covering all submodules and coordinator behavior). From the repository root with the Visual Studio x64 Build Tools environment loaded (`vcvars64.bat`):

```bat
REM Native C++ compilation check (/TP)
mkdir "%TEMP%\odom_cpp" 2>nul
cl /nologo /W4 /WX /TP /IQuadraLearn_ESP32\lib\Odometry\src /Itests\odometry /Fo"%TEMP%\odom_cpp/" ^
  QuadraLearn_ESP32\lib\Odometry\src\math_transforms\math_transforms.cpp ^
  QuadraLearn_ESP32\lib\Odometry\src\anchor_manager\anchor_manager.cpp ^
  QuadraLearn_ESP32\lib\Odometry\src\yaw_estimator\yaw_estimator.cpp ^
  QuadraLearn_ESP32\lib\Odometry\src\position_estimator\position_estimator.cpp ^
  QuadraLearn_ESP32\lib\Odometry\src\odometry.cpp ^
  tests\odometry\test_math_transforms.cpp ^
  tests\odometry\test_anchor_manager.cpp ^
  tests\odometry\test_yaw_estimator.cpp ^
  tests\odometry\test_position_estimator.cpp ^
  tests\odometry\test_odometry_coordinator.cpp ^
  tests\odometry\test_main.cpp ^
  /Fe:"%TEMP%\odom_cpp\odom_tests_cpp.exe" && "%TEMP%\odom_cpp\odom_tests_cpp.exe"

REM Native strict-C compilation check (/TC)
mkdir "%TEMP%\odom_c" 2>nul
cl /nologo /W4 /WX /TC /IQuadraLearn_ESP32\lib\Odometry\src /Itests\odometry /Fo"%TEMP%\odom_c/" ^
  QuadraLearn_ESP32\lib\Odometry\src\math_transforms\math_transforms.cpp ^
  QuadraLearn_ESP32\lib\Odometry\src\anchor_manager\anchor_manager.cpp ^
  QuadraLearn_ESP32\lib\Odometry\src\yaw_estimator\yaw_estimator.cpp ^
  QuadraLearn_ESP32\lib\Odometry\src\position_estimator\position_estimator.cpp ^
  QuadraLearn_ESP32\lib\Odometry\src\odometry.cpp ^
  tests\odometry\test_math_transforms.cpp ^
  tests\odometry\test_anchor_manager.cpp ^
  tests\odometry\test_yaw_estimator.cpp ^
  tests\odometry\test_position_estimator.cpp ^
  tests\odometry\test_odometry_coordinator.cpp ^
  tests\odometry\test_main.cpp ^
  /Fe:"%TEMP%\odom_c\odom_tests_c.exe" && "%TEMP%\odom_c\odom_tests_c.exe"
```
