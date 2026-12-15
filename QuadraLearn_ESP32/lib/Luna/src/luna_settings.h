/**
 * @file luna_settings.h
 * @brief Hardware, geometry, calibration, and timing configuration for lib/Luna.
 *
 * All GPIO pins default to -1 (fail-closed) in luna_settings_default() so pins
 * are never silently hardcoded inside the driver. Confirmed free GPIOs on the
 * QuadraLearn ESP32-S3-DevKitC-1 N16R8 board:
 *   - servo_pot_gpio = 10  (ADC1_CH9, pan-servo potentiometer feedback)
 *   - uart_rx_gpio   = 13  (UART1 RX <- TF-Luna TX, RX-only)
 *   - servo_pwm_gpio = 14  (LEDC pan-servo PWM output)
 * See lib/Luna/INTEGRATION_NOTES.md for the full peripheral ownership map.
 */
#ifndef QUADRALEARN_LUNA_SETTINGS_H
#define QUADRALEARN_LUNA_SETTINGS_H

#include <stdint.h>

/** @brief Maximum supported sensor-to-pot latency compensation [us]. */
#define LUNA_MAX_DELAY_US 190000ULL

/** @brief Complete configuration record for luna_service_initialize(). */
typedef struct {
    /* Hardware peripherals (ESP32-S3: UART1 + LEDC + ESP-IDF ADC). */
    int uart_num;                       /**< UART peripheral index (must be 1; UART0=RPi, UART2=BNO085). */
    int uart_rx_gpio;                   /**< ESP32 RX GPIO connected to TF-Luna TX (-1 = unconfigured). */
    uint32_t uart_baud;                 /**< TF-Luna baud rate [bps], default 115200. */
    int servo_pwm_gpio;                 /**< Pan-servo PWM GPIO driven by LEDC (-1 = unconfigured). */
    int servo_ledc_channel;             /**< LEDC channel index (0..7 on ESP32-S3), default 0. */
    int servo_ledc_timer;               /**< LEDC timer index (0..3 on ESP32-S3), default 0. */
    int servo_pot_gpio;                 /**< Pan-servo potentiometer ADC GPIO (-1 = unconfigured). */

    /* Range and signal-strength obstacle acceptance bounds. */
    float min_range_m;                  /**< Minimum accepted obstacle range [m], default 0.20f. */
    float max_range_m;                  /**< Maximum accepted obstacle range [m], default 8.00f. */
    uint16_t min_strength;              /**< Minimum accepted signal strength, default 100. */
    uint16_t max_strength;              /**< Maximum accepted signal strength (65535 = saturated), default 65534. */

    /* Mounting geometry in body frame B (+X forward, +Y left, +Z up). */
    float mount_x_m;                    /**< Pan-servo pivot X in body frame [m], default 0.2035f. */
    float mount_y_m;                    /**< Pan-servo pivot Y in body frame [m], default -0.0054f. */
    float mount_z_m;                    /**< Pan-servo pivot Z in body frame [m], default -0.023008f. */
    float mount_pitch_rad;              /**< Fixed mount pitch [rad] (positive pitches nose down), default 0.0f. */
    float axis_offset_x_m;              /**< Horizontal offset from pan axis to sensor reference [m], default 0.0455f. */
    float axis_offset_z_m;              /**< Vertical offset from pan axis to optical axis [m], default 0.02305f. */
    float range_offset_m;               /**< Calibrated additive range bias [m], default -0.020f. */
    float floor_margin_m;               /**< Reject points with z_level + h_body <= floor_margin_m [m], default 0.03f. */
    float default_body_height_m;        /**< Fallback body-origin height when walking posture is unavailable [m], default 0.15f. */

    /* Servo calibration and sweep limits. */
    float home_v;                       /**< Potentiometer voltage at 0 rad (straight ahead) [V], default 1.65f. */
    float home_pwm_us;                  /**< PWM pulse width at 0 rad [us], default 1500.0f. */
    float us_per_v;                     /**< PWM pulse slope vs potentiometer voltage [us/V], default 1000.0f. */
    float rad_per_v;                    /**< Pan angle slope vs potentiometer voltage [rad/V], default 1.57f. */
    float arc_rad;                      /**< Configured total sweep arc [rad] (+/- arc_rad/2), default PI/2. */
    float sec_per_sweep;                /**< Configured one-way sweep duration [s], default 1.5f. */
    float min_arc_rad;                  /**< Minimum allowed sweep arc [rad], default PI/12. */
    float max_arc_rad;                  /**< Maximum allowed sweep arc [rad], default PI. */
    float min_sec_per_sweep;            /**< Minimum allowed one-way sweep duration [s], default 0.3f. */
    float max_sec_per_sweep;            /**< Maximum allowed one-way sweep duration [s], default 10.0f. */

    /* Timing and freshness (ESP32 monotonic microsecond clock). */
    uint64_t delay_us;                  /**< Sensor-to-potentiometer latency compensation [us], default 0. */
    uint64_t pot_sample_period_us;      /**< Potentiometer sampling period [us], default 10000 (100 Hz). */
    uint64_t sweep_step_period_us;      /**< Sweep update period [us], default 20000 (50 Hz). */
    uint64_t max_sensor_age_us;         /**< Maximum age for TF-Luna and IMU samples [us], default 250000. */
    uint64_t max_point_age_us;          /**< Maximum retention age for buffered obstacle points [us], default 500000. */
    uint64_t min_point_interval_us;     /**< Minimum interval between buffered obstacle points [us], default 40000 (25 Hz; 0 = disabled). */
    uint32_t max_uart_bytes_per_update; /**< Hard per-tick UART RX drain cap [bytes], default 64. */
} LunaSettings;

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Return default LunaSettings with fail-closed (-1) GPIO assignments.
 * Callers must populate uart_rx_gpio, servo_pwm_gpio, and servo_pot_gpio before
 * calling luna_service_initialize().
 */
LunaSettings luna_settings_default(void);

#ifdef __cplusplus
}
#endif

#endif /* QUADRALEARN_LUNA_SETTINGS_H */
