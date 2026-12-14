# `lib/Luna` Deferred Firmware Integration Notes

> **Status:** `lib/Luna` is self-contained and verified via host unit tests, C11/C++11 public header hygiene checks, and direct ESP32-S3 cross-compilation. Existing firmware files (`hardware_settings.*`, `team.cpp`, `request_router.cpp`) were intentionally left unmodified during module creation.

---

## 1. Confirmed Free ESP32-S3-DevKitC-1 N16R8 Peripherals & GPIOs

Audited against `lib/Configuration/src/hardware_settings.cpp`, `lib/Communication/src/communication.cpp`, `lib/Feedback/src/internal/feedback_adc.cpp`, `lib/Imu/src/internal/imu_port.cpp`, and `lib/ServoOutput/src/internal/servo_pwm.cpp`:

| Resource | Owner | Details |
| --- | --- | --- |
| **UART0** (`GPIO 21` RX, `GPIO 43` TX) | `Communication` | 115200 baud RPi link (`ARDUINO_USB_CDC_ON_BOOT=0`) |
| **UART2** (`GPIO 39` RX, `GPIO 38` TX) | `Imu` | 3 Mbps BNO085 SH-2 UART |
| **UART1** | **`Luna` (FREE)** | RX-only (`115200` 8N1 via ESP-IDF `driver/uart.h`, `tx = UART_PIN_NO_CHANGE`) |
| **MCPWM0 & MCPWM1** (6 timers, 12 ch) | `ServoOutput` | 12 leg servos (`3, 7, 15, 16, 18, 40, 41, 42, 45, 46, 47, 48`) |
| **LEDC** (Low-Speed, 14-bit max on S3) | **`Luna` (FREE)** | `LEDC_TIMER_0`, `LEDC_CHANNEL_0`, 50 Hz, `LEDC_TIMER_14_BIT`, `[500, 2500]` µs |
| **ADC1 / ADC2** (`12-bit`, `12 dB`, eFuse TP fit) | `Feedback` + **`Luna`** | `Feedback` uses `1, 2, 4, 5, 6, 8, 9, 11, 12, 17, 19, 20`; single calibrated read |

### Confirmed Free GPIOs Assigned to `Luna`

All other GPIOs on ESP32-S3 N16R8 are assigned (`1–9, 11–12, 15–21, 38–43, 45–48`), absent (`22–25`), internal SPI Flash/Octal PSRAM (`26–37`), BOOT strap (`0`), or wired to the onboard USB-UART RXD bridge (`44`). The 3 clean remaining GPIOs are:

- **`servo_pot_gpio = 10`** (`ADC1_CH9` — the only remaining ADC1 pin on the board)
- **`uart_rx_gpio   = 13`** (`UART1 RX` <- TF-Luna TX)
- **`servo_pwm_gpio = 14`** (`LEDC_CHANNEL_0` -> pan-servo PWM signal)

> **Note:** `luna_settings_default()` intentionally sets all three GPIO fields to `-1` (fail-closed) so pins are never silently hardcoded inside the driver. Populate them explicitly in `ROBOT_LUNA_SETTINGS` below.

---

## 2. Deferred 3-File Firmware Hookup Snippets

### File 1: `QuadraLearn_ESP32/lib/Configuration/src/hardware_settings.h` & `.cpp`

In `hardware_settings.h`:
```c
#include "luna_settings.h"

/* Inside extern "C": */
extern const LunaSettings ROBOT_LUNA_SETTINGS;
```

In `hardware_settings.cpp`:
```cpp
/* TF-Luna pan-sweeping LiDAR: UART1 RX-only + LEDC 50 Hz 14-bit PWM + ADC1_CH9 pot. */
const LunaSettings ROBOT_LUNA_SETTINGS = {
    1,       /* uart_num (UART_NUM_1; UART0=RPi, UART2=BNO085) */
    13,      /* uart_rx_gpio (TF-Luna TX -> ESP32 GPIO 13) */
    115200U, /* uart_baud */
    14,      /* servo_pwm_gpio (LEDC pan-servo PWM) */
    0,       /* servo_ledc_channel (LEDC_CHANNEL_0) */
    0,       /* servo_ledc_timer (LEDC_TIMER_0) */
    10,      /* servo_pot_gpio (ADC1_CH9 pan-servo pot) */

    0.20f,   /* min_range_m */
    8.00f,   /* max_range_m */
    100U,    /* min_strength */
    65534U,  /* max_strength */

    0.2035f,    /* mount_x_m */
    -0.0054f,   /* mount_y_m */
    -0.023008f, /* mount_z_m */
    0.0f,       /* mount_pitch_rad */
    0.0455f,    /* axis_offset_x_m */
    0.02305f,   /* axis_offset_z_m */
    -0.020f,    /* range_offset_m */
    0.03f,      /* floor_margin_m */
    0.15f,      /* default_body_height_m */

    1.65f,                 /* home_v (replace with bench-calibrated value) */
    1500.0f,               /* home_pwm_us */
    1000.0f,               /* us_per_v (replace with bench-calibrated value) */
    1.57f,                 /* rad_per_v (replace with bench-calibrated value) */
    1.5707963267948966f,   /* arc_rad (PI/2) */
    1.5f,                  /* sec_per_sweep */
    0.2617993877991494f,   /* min_arc_rad (PI/12) */
    3.1415926535897932f,   /* max_arc_rad (PI) */
    0.3f,                  /* min_sec_per_sweep */
    10.0f,                 /* max_sec_per_sweep */

    0ULL,      /* delay_us (bench-measure sensor-to-pot lag, max 190000) */
    10000ULL,  /* pot_sample_period_us (100 Hz) */
    20000ULL,  /* sweep_step_period_us (50 Hz) */
    250000ULL, /* max_sensor_age_us */
    64U        /* max_uart_bytes_per_update */
};
```

### File 2: `QuadraLearn_ESP32/src/robot/team.cpp`

```cpp
#include "team.h"
#include "hardware_settings.h"
#include "luna_service.h"
#include "odometry_service.h"
#include <esp_timer.h>

static int luna_init_attempted = 0;

void team_update(const JointFeedbackSnapshot *feedback,
                 const ImuSnapshot *imu,
                 const LocomotionStatus *walking)
{
    uint64_t now_us = (uint64_t)esp_timer_get_time();
    if (!luna_init_attempted) {
        luna_init_attempted = 1;
        (void)luna_service_initialize(&ROBOT_LUNA_SETTINGS);
    }
    odometry_service_update(feedback, imu, walking, now_us);
    luna_service_update(imu, walking, now_us);
}
```
*(Alternatively, call `luna_service_initialize(&ROBOT_LUNA_SETTINGS)` once inside `robot_runtime_initialize()` after `servo_feedback_initialize()` and `imu_initialize()`.)*

### File 3: `QuadraLearn_ESP32/lib/Communication/src/request_router.cpp`

1. Copy (or move) `lib/Luna/src/internal/luna_protocol_draft.h/.cpp` to `lib/Communication/src/internal/luna_protocol.h/.cpp` (or `#include "internal/luna_protocol_draft.h"` from `lib/Luna/src/`).
2. Add `"luna/get_snapshot"` to `read_services` in `system_reply()` (`reads[]` array count `4 -> 5`).
3. Add the `"luna"` module branch next to `"odometry"` in `dispatch()`:
```cpp
    else if (same(module, "luna"))
    {
        cJSON *data = NULL;
        error = luna_protocol_handle(command, params, now_us, &data);
        cJSON *o = basic_reply(1, id, module, error == NULL, error ? error : "COMM_OK");
        if (data && !cJSON_AddItemToObject(o, "data", data))
        {
            cJSON_Delete(data);
            cJSON_Delete(o);
            o = NULL;
        }
        retain_reply(o, 1, id, module);
    }
```

---

## 3. Wire Protocol Summary (`module = "luna"`)

| Command | `params` | Behavior |
| --- | --- | --- |
| `get_snapshot` | `{}` | Returns snapshot metadata + drains buffered `points_xy_m` when `quality == "VALID"` (`[]` otherwise) |
| `start_sweep` | `{}` | Starts continuous triangle sweep (resets sweep timing anchor); returns metadata with `points_xy_m: []` |
| `stop_sweep` | `{}` | Stops sweep, resets sweep direction to `+1`, commands `0 rad`; returns metadata with `points_xy_m: []` |
| `set_angle` | `{"angle_rad": <float>}` | Validates finite `angle_rad` within `[-max_arc_rad/2, +max_arc_rad/2]` (`COMM_BAD_PARAMS` otherwise), stops sweep, commands angle |
