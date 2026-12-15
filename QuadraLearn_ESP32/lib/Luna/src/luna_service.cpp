/*
 * Cooperative TF-Luna pan-sweeping LiDAR service for QuadraLearn_ESP32.
 *
 * Non-blocking, zero heap allocation, bounded UART drain per update,
 * single calibrated ADC read per pot period, and truthful MeasurementQuality
 * reporting aligned with Feedback, IMU, and Odometry services.
 */
#include "luna_service.h"
#include "internal/luna_projection.h"
#include "internal/luna_servo_hw.h"
#include "internal/tf_luna_uart.h"
#include <math.h>
#include <string.h>

static const float LUNA_PI_F = 3.14159265358979323846f;
static const float LUNA_HALF_PI_F = 1.57079632679489661923f;
static const float LUNA_PI_OVER_12_F = 0.26179938779914943654f;

static const uint32_t LUNA_MAX_UART_CHUNK_BYTES = 256U;
static const uint32_t LUNA_MAX_UART_BAUD = 5000000U; /* ESP32-S3 SOC_UART_BITRATE_MAX */
static const uint64_t LUNA_SWEEP_MAX_DT_FLOOR_US = 100000ULL; /* 100 ms stall guard */
static const uint64_t LUNA_U64_MAX = ~((uint64_t)0ULL);

typedef struct {
    int initialized;
    LunaSettings settings;

    TfLunaParser parser;
    LunaAngleHistory angle_history;
    LunaPointBuffer point_buf;

    MeasurementQuality quality;
    LunaServiceStatus status;

    int has_valid_rx;
    uint64_t last_valid_rx_us;
    uint32_t rx_frames_ok;
    uint32_t rx_checksum_errors;
    int has_pushed_point;
    uint64_t last_point_push_us;

    int pot_sampled_once;
    uint64_t last_pot_sample_us;
    int has_valid_pot;
    int pot_fault;
    float current_angle_rad;

    int pwm_fault;
    int sweeping;
    int sweep_clock_armed;
    uint64_t last_sweep_step_us;
    float sweep_angle_rad;
    float sweep_dir;
} LunaServiceState;

static LunaServiceState g_svc;

static int is_valid_esp32s3_gpio(int gpio)
{
    /* ESP32-S3 N16R8: GPIOs 0..48 valid except 22..25 (absent) and 26..37 (Flash/Octal PSRAM). */
    if (gpio < 0 || gpio > 48) {
        return 0;
    }
    if (gpio >= 22 && gpio <= 37) {
        return 0;
    }
    return 1;
}

static int is_valid_esp32s3_adc_gpio(int gpio)
{
    /* ESP32-S3 SAR ADC channels exist only on GPIO 1..10 (ADC1) and GPIO 11..20 (ADC2). */
    return (gpio >= 1 && gpio <= 20) ? 1 : 0;
}

static int validate_settings(const LunaSettings *s)
{
    if (s == NULL) {
        return 0;
    }
    /* UART0 belongs to RPi Communication, UART2 belongs to BNO085 IMU. */
    if (s->uart_num != 1 || s->uart_baud == 0U || s->uart_baud > LUNA_MAX_UART_BAUD) {
        return 0;
    }
    if (!is_valid_esp32s3_gpio(s->uart_rx_gpio) ||
        !is_valid_esp32s3_gpio(s->servo_pwm_gpio) ||
        !is_valid_esp32s3_adc_gpio(s->servo_pot_gpio)) {
        return 0;
    }
    if (s->uart_rx_gpio == s->servo_pwm_gpio ||
        s->uart_rx_gpio == s->servo_pot_gpio ||
        s->servo_pwm_gpio == s->servo_pot_gpio) {
        return 0;
    }
    if (s->servo_ledc_channel < 0 || s->servo_ledc_channel >= 8 ||
        s->servo_ledc_timer < 0 || s->servo_ledc_timer >= 4) {
        return 0;
    }

    if (!isfinite(s->min_range_m) || !isfinite(s->max_range_m) ||
        s->min_range_m <= 0.0f || s->max_range_m <= s->min_range_m) {
        return 0;
    }
    if (s->min_strength > s->max_strength) {
        return 0;
    }

    if (!isfinite(s->mount_x_m) || !isfinite(s->mount_y_m) || !isfinite(s->mount_z_m) ||
        !isfinite(s->mount_pitch_rad) || !isfinite(s->axis_offset_x_m) ||
        !isfinite(s->axis_offset_z_m) || !isfinite(s->range_offset_m) ||
        !isfinite(s->floor_margin_m) || !isfinite(s->default_body_height_m) ||
        s->default_body_height_m <= 0.0f) {
        return 0;
    }

    if (!isfinite(s->home_v) || !isfinite(s->home_pwm_us) ||
        !isfinite(s->us_per_v) || !isfinite(s->rad_per_v) ||
        !isfinite(s->arc_rad) || !isfinite(s->sec_per_sweep) ||
        !isfinite(s->min_arc_rad) || !isfinite(s->max_arc_rad) ||
        !isfinite(s->min_sec_per_sweep) || !isfinite(s->max_sec_per_sweep)) {
        return 0;
    }
    if (s->home_pwm_us < 500.0f || s->home_pwm_us > 2500.0f) {
        return 0;
    }
    if (fabsf(s->rad_per_v) <= 1.0e-6f ||
        fabsf(s->us_per_v) <= 1.0e-6f ||
        !isfinite(s->us_per_v / s->rad_per_v)) {
        return 0;
    }
    if (s->min_arc_rad <= 0.0f || s->max_arc_rad < s->min_arc_rad ||
        s->max_arc_rad > (2.0f * LUNA_PI_F) ||
        s->arc_rad < s->min_arc_rad || s->arc_rad > s->max_arc_rad) {
        return 0;
    }
    if (s->min_sec_per_sweep <= 0.0f || s->max_sec_per_sweep < s->min_sec_per_sweep ||
        s->sec_per_sweep < s->min_sec_per_sweep || s->sec_per_sweep > s->max_sec_per_sweep ||
        !isfinite(s->arc_rad / s->sec_per_sweep)) {
        return 0;
    }

    if (s->delay_us > LUNA_MAX_DELAY_US ||
        s->pot_sample_period_us == 0ULL ||
        s->sweep_step_period_us == 0ULL ||
        s->max_sensor_age_us == 0ULL ||
        s->max_point_age_us == 0ULL ||
        s->max_uart_bytes_per_update == 0U ||
        s->max_uart_bytes_per_update > LUNA_MAX_UART_CHUNK_BYTES) {
        return 0;
    }

    return 1;
}

static uint32_t angle_to_pwm_us(const LunaSettings *s, float angle_rad)
{
    float us_per_rad = s->us_per_v / s->rad_per_v;
    float raw_us = s->home_pwm_us + angle_rad * us_per_rad;
    if (!isfinite(raw_us) || raw_us < 500.0f) {
        return 500U;
    }
    if (raw_us > 2500.0f) {
        return 2500U;
    }
    return (uint32_t)(raw_us + 0.5f);
}

static int imu_attitude_fresh(const ImuSnapshot *imu, uint64_t now_us, uint64_t max_age_us)
{
    if (imu == NULL) {
        return 0;
    }
    if (imu->roll.quality != MEASUREMENT_VALID || imu->pitch.quality != MEASUREMENT_VALID) {
        return 0;
    }
    if (!isfinite(imu->roll.value_rad) || !isfinite(imu->pitch.value_rad)) {
        return 0;
    }
    if (imu->roll.sampled_at_us > now_us || imu->pitch.sampled_at_us > now_us) {
        return 0;
    }
    if ((now_us - imu->roll.sampled_at_us) > max_age_us ||
        (now_us - imu->pitch.sampled_at_us) > max_age_us) {
        return 0;
    }
    return 1;
}

static float resolve_body_height_m(const LocomotionStatus *walking, float fallback_m)
{
    if (walking != NULL &&
        walking->planned_posture_valid &&
        isfinite(walking->planned_posture.height_m) &&
        walking->planned_posture.height_m > 0.0) {
        return (float)walking->planned_posture.height_m;
    }
    return fallback_m;
}

LunaSettings luna_settings_default(void)
{
    LunaSettings s;
    memset(&s, 0, sizeof(s));

    /* Fail-closed GPIO defaults (-1). Confirmed free ESP32-S3 pins:
     *   servo_pot_gpio = 10, uart_rx_gpio = 13, servo_pwm_gpio = 14
     */
    s.uart_num = 1;
    s.uart_rx_gpio = -1;
    s.uart_baud = 115200U;
    s.servo_pwm_gpio = -1;
    s.servo_ledc_channel = 0;
    s.servo_ledc_timer = 0;
    s.servo_pot_gpio = -1;

    s.min_range_m = 0.20f;
    s.max_range_m = 8.00f;
    s.min_strength = 100U;
    s.max_strength = 65534U;

    s.mount_x_m = 0.2035f;
    s.mount_y_m = -0.0054f;
    s.mount_z_m = -0.023008f;
    s.mount_pitch_rad = 0.0f;
    s.axis_offset_x_m = 0.0455f;
    s.axis_offset_z_m = 0.02305f;
    s.range_offset_m = -0.020f;
    s.floor_margin_m = 0.03f;
    s.default_body_height_m = 0.15f;

    s.home_v = 1.65f;
    s.home_pwm_us = 1500.0f;
    s.us_per_v = 1000.0f;
    s.rad_per_v = 1.57f;
    s.arc_rad = LUNA_HALF_PI_F;
    s.sec_per_sweep = 1.5f;
    s.min_arc_rad = LUNA_PI_OVER_12_F;
    s.max_arc_rad = LUNA_PI_F;
    s.min_sec_per_sweep = 0.3f;
    s.max_sec_per_sweep = 10.0f;

    s.delay_us = 0ULL;
    s.pot_sample_period_us = 10000ULL;
    s.sweep_step_period_us = 20000ULL;
    s.max_sensor_age_us = 250000ULL;
    s.max_point_age_us = 500000ULL;
    s.min_point_interval_us = 40000ULL;
    s.max_uart_bytes_per_update = 64U;

    return s;
}

int luna_service_initialize(const LunaSettings *settings)
{
    if (g_svc.initialized) {
        tf_luna_uart_deinit();
        luna_servo_hw_deinit();
    }
    memset(&g_svc, 0, sizeof(g_svc));
    g_svc.quality = MEASUREMENT_UNAVAILABLE;
    g_svc.status = LUNA_SVC_UNINITIALIZED;
    g_svc.current_angle_rad = NAN;
    g_svc.sweep_dir = 1.0f;

    if (!validate_settings(settings)) {
        return 0;
    }

    uint32_t home_pwm_us = angle_to_pwm_us(settings, 0.0f);
    if (!tf_luna_uart_init(settings->uart_num, settings->uart_rx_gpio, settings->uart_baud)) {
        g_svc.status = LUNA_SVC_HW_ERROR;
        g_svc.quality = MEASUREMENT_READ_ERROR;
        return 0;
    }
    if (!luna_servo_hw_init(settings->servo_pwm_gpio,
                            settings->servo_ledc_channel,
                            settings->servo_ledc_timer,
                            settings->servo_pot_gpio,
                            home_pwm_us)) {
        tf_luna_uart_deinit();
        g_svc.status = LUNA_SVC_HW_ERROR;
        g_svc.quality = MEASUREMENT_READ_ERROR;
        return 0;
    }

    g_svc.settings = *settings;
    tf_luna_parser_reset(&g_svc.parser);
    luna_angle_history_reset(&g_svc.angle_history);
    luna_point_buffer_clear(&g_svc.point_buf);

    g_svc.initialized = 1;
    g_svc.sweeping = 0;
    g_svc.sweep_clock_armed = 0;
    g_svc.sweep_angle_rad = 0.0f;
    g_svc.sweep_dir = 1.0f;
    g_svc.status = LUNA_SVC_NO_SIGNAL;
    g_svc.quality = MEASUREMENT_UNAVAILABLE;
    return 1;
}

void luna_service_update(const ImuSnapshot *imu,
                         const LocomotionStatus *walking,
                         uint64_t now_us)
{
    if (!g_svc.initialized) {
        return;
    }

    /* 1. Calibrated single-shot potentiometer sampling (100 Hz default; immediate on first tick). */
    int pot_due = 0;
    if (!g_svc.pot_sampled_once) {
        pot_due = 1;
    } else if (now_us < g_svc.last_pot_sample_us) {
        /* Re-anchor on non-monotonic clock jump so pot sampling never freezes. */
        g_svc.last_pot_sample_us = now_us;
        pot_due = 1;
    } else if ((now_us - g_svc.last_pot_sample_us) >= g_svc.settings.pot_sample_period_us) {
        pot_due = 1;
    }

    if (pot_due) {
        g_svc.last_pot_sample_us = now_us;
        g_svc.pot_sampled_once = 1;
        float pot_v = 0.0f;
        if (luna_servo_hw_read_pot_v(&pot_v) && isfinite(pot_v)) {
            float angle_rad = (pot_v - g_svc.settings.home_v) * g_svc.settings.rad_per_v;
            if (isfinite(angle_rad)) {
                g_svc.current_angle_rad = angle_rad;
                g_svc.has_valid_pot = 1;
                g_svc.pot_fault = 0;
                luna_angle_history_push(&g_svc.angle_history, now_us, angle_rad);
            } else {
                g_svc.pot_fault = 1;
                g_svc.current_angle_rad = NAN;
            }
        } else {
            g_svc.pot_fault = 1;
            g_svc.current_angle_rad = NAN;
        }
    }

    /* 2. Continuous pan-servo triangle sweep (50 Hz default; anchored safely on first tick after start). */
    if (g_svc.sweeping) {
        if (!g_svc.sweep_clock_armed) {
            g_svc.last_sweep_step_us = now_us;
            g_svc.sweep_clock_armed = 1;
        } else if (now_us < g_svc.last_sweep_step_us) {
            g_svc.last_sweep_step_us = now_us;
        } else {
            uint64_t dt_us = now_us - g_svc.last_sweep_step_us;
            if (dt_us >= g_svc.settings.sweep_step_period_us) {
                uint64_t max_dt_us = (g_svc.settings.sweep_step_period_us > (LUNA_U64_MAX / 5ULL))
                                         ? LUNA_U64_MAX
                                         : (g_svc.settings.sweep_step_period_us * 5ULL);
                if (max_dt_us < LUNA_SWEEP_MAX_DT_FLOOR_US) {
                    max_dt_us = LUNA_SWEEP_MAX_DT_FLOOR_US;
                }
                g_svc.last_sweep_step_us = now_us;
                if (dt_us <= max_dt_us) {
                    float dt_s = (float)((double)dt_us * 1.0e-6);
                    float half_arc = g_svc.settings.arc_rad * 0.5f;
                    float speed_rad_s = g_svc.settings.arc_rad / g_svc.settings.sec_per_sweep;

                    g_svc.sweep_angle_rad += g_svc.sweep_dir * speed_rad_s * dt_s;
                    if (g_svc.sweep_dir > 0.0f && g_svc.sweep_angle_rad >= half_arc) {
                        g_svc.sweep_angle_rad = half_arc;
                        g_svc.sweep_dir = -1.0f;
                    } else if (g_svc.sweep_dir < 0.0f && g_svc.sweep_angle_rad <= -half_arc) {
                        g_svc.sweep_angle_rad = -half_arc;
                        g_svc.sweep_dir = 1.0f;
                    }

                    uint32_t pwm_us = angle_to_pwm_us(&g_svc.settings, g_svc.sweep_angle_rad);
                    if (luna_servo_hw_write_pwm_us(pwm_us)) {
                        g_svc.pwm_fault = 0;
                    } else {
                        g_svc.pwm_fault = 1;
                    }
                }
            }
        }
    }

    /* 3. Bounded UART RX drain & TF-Luna frame parsing (max_uart_bytes_per_update cap). */
    uint8_t rx_buf[LUNA_MAX_UART_CHUNK_BYTES];
    uint32_t max_read = g_svc.settings.max_uart_bytes_per_update;
    if (max_read > LUNA_MAX_UART_CHUNK_BYTES) {
        max_read = LUNA_MAX_UART_CHUNK_BYTES;
    }
    uint32_t bytes_read = tf_luna_uart_read(rx_buf, max_read);

    int imu_ok = imu_attitude_fresh(imu, now_us, g_svc.settings.max_sensor_age_us);
    int hw_ok = (!g_svc.pot_fault && !g_svc.pwm_fault && g_svc.has_valid_pot);
    float body_height_m = resolve_body_height_m(walking, g_svc.settings.default_body_height_m);

    for (uint32_t i = 0U; i < bytes_read; ++i) {
        TfLunaFrame frame;
        TfLunaParseResult res = tf_luna_parse_byte(&g_svc.parser,
                                                   rx_buf[i],
                                                   g_svc.settings.min_range_m,
                                                   g_svc.settings.max_range_m,
                                                   g_svc.settings.min_strength,
                                                   g_svc.settings.max_strength,
                                                   &frame);
        if (res == TF_LUNA_PARSE_CHECKSUM_ERR) {
            g_svc.rx_checksum_errors++;
        } else if (res == TF_LUNA_PARSE_OUT_OF_RANGE) {
            /* Checksum-valid open-space / saturated packet proves sensor liveness;
             * refresh timestamp without pushing an obstacle point.
             */
            g_svc.rx_frames_ok++;
            g_svc.has_valid_rx = 1;
            g_svc.last_valid_rx_us = now_us;
        } else if (res == TF_LUNA_PARSE_OK) {
            g_svc.rx_frames_ok++;
            g_svc.has_valid_rx = 1;
            g_svc.last_valid_rx_us = now_us;

            int point_due = 0;
            if (g_svc.settings.min_point_interval_us == 0ULL || !g_svc.has_pushed_point) {
                point_due = 1;
            } else if (now_us < g_svc.last_point_push_us) {
                /* Re-anchor on non-monotonic clock jump so point emission never freezes. */
                point_due = 1;
            } else if ((now_us - g_svc.last_point_push_us) >= g_svc.settings.min_point_interval_us) {
                point_due = 1;
            }

            if (imu_ok && hw_ok && point_due) {
                uint64_t target_time_us = (now_us >= g_svc.settings.delay_us)
                                              ? (now_us - g_svc.settings.delay_us)
                                              : 0ULL;
                float servo_angle_rad = 0.0f;
                if (luna_angle_history_interpolate(&g_svc.angle_history, target_time_us, &servo_angle_rad)) {
                    float x_m = 0.0f;
                    float y_m = 0.0f;
                    if (luna_project_point(&g_svc.settings,
                                           frame.distance_m,
                                           servo_angle_rad,
                                           (float)imu->roll.value_rad,
                                           (float)imu->pitch.value_rad,
                                           body_height_m,
                                           &x_m,
                                           &y_m,
                                           NULL)) {
                        LunaPoint pt;
                        pt.x_m = x_m;
                        pt.y_m = y_m;
                        pt.sampled_at_us = now_us;
                        luna_point_buffer_push(&g_svc.point_buf, &pt);
                        g_svc.has_pushed_point = 1;
                        g_svc.last_point_push_us = now_us;
                    }
                }
            }
        }
    }

    /* 4. Expire stale buffered points and evaluate truthful service status and measurement quality. */
    luna_point_buffer_expire(&g_svc.point_buf, now_us, g_svc.settings.max_point_age_us);

    int rx_fresh = g_svc.has_valid_rx &&
                   (now_us >= g_svc.last_valid_rx_us) &&
                   ((now_us - g_svc.last_valid_rx_us) <= g_svc.settings.max_sensor_age_us);

    if (g_svc.pot_fault || g_svc.pwm_fault || !g_svc.has_valid_pot) {
        g_svc.status = LUNA_SVC_HW_ERROR;
        g_svc.quality = MEASUREMENT_READ_ERROR;
        luna_point_buffer_clear(&g_svc.point_buf);
        g_svc.has_pushed_point = 0;
    } else if (!rx_fresh) {
        g_svc.status = LUNA_SVC_NO_SIGNAL;
        g_svc.quality = MEASUREMENT_UNAVAILABLE;
        luna_point_buffer_clear(&g_svc.point_buf);
        g_svc.has_pushed_point = 0;
    } else if (!imu_ok) {
        g_svc.status = LUNA_SVC_IMU_UNAVAILABLE;
        g_svc.quality = MEASUREMENT_UNAVAILABLE;
        luna_point_buffer_clear(&g_svc.point_buf);
        g_svc.has_pushed_point = 0;
    } else {
        g_svc.status = LUNA_SVC_OK;
        g_svc.quality = MEASUREMENT_VALID;
    }
}

void luna_service_get_snapshot(LunaSnapshot *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->quality = g_svc.quality;
    out->status = g_svc.status;
    out->sampled_at_us = g_svc.last_valid_rx_us;
    out->servo_angle_rad = (g_svc.initialized && g_svc.has_valid_pot && !g_svc.pot_fault)
                               ? g_svc.current_angle_rad
                               : NAN;
    out->sweeping = g_svc.initialized ? g_svc.sweeping : 0;
    out->rx_frames_ok = g_svc.rx_frames_ok;
    out->rx_checksum_errors = g_svc.rx_checksum_errors;

    if (g_svc.initialized && g_svc.quality == MEASUREMENT_VALID) {
        out->point_count = luna_point_buffer_copy(&g_svc.point_buf, out->points, (uint32_t)LUNA_MAX_POINTS);
    } else {
        out->point_count = 0U;
    }
}

uint32_t luna_service_take_points(LunaPoint *out_points, uint32_t max_points)
{
    if (!g_svc.initialized || g_svc.quality != MEASUREMENT_VALID || out_points == NULL || max_points == 0U) {
        return 0U;
    }
    return luna_point_buffer_take(&g_svc.point_buf, out_points, max_points);
}

int luna_service_start_sweep(void)
{
    if (!g_svc.initialized) {
        return 0;
    }
    if (!g_svc.sweeping) {
        float half_arc = g_svc.settings.arc_rad * 0.5f;
        if (g_svc.sweep_angle_rad >= half_arc) {
            g_svc.sweep_dir = -1.0f;
        } else if (g_svc.sweep_angle_rad <= -half_arc) {
            g_svc.sweep_dir = 1.0f;
        }
        g_svc.sweeping = 1;
        g_svc.sweep_clock_armed = 0; /* Re-anchor on next update() so idle duration never creates a large dt jump. */
    }
    return 1;
}

int luna_service_stop_sweep(void)
{
    if (!g_svc.initialized) {
        return 0;
    }
    g_svc.sweeping = 0;
    g_svc.sweep_clock_armed = 0;
    g_svc.sweep_dir = 1.0f;

    uint32_t pwm_us = angle_to_pwm_us(&g_svc.settings, 0.0f);
    if (!luna_servo_hw_write_pwm_us(pwm_us)) {
        g_svc.pwm_fault = 1;
        g_svc.status = LUNA_SVC_HW_ERROR;
        g_svc.quality = MEASUREMENT_READ_ERROR;
        luna_point_buffer_clear(&g_svc.point_buf);
        g_svc.has_pushed_point = 0;
        return 0;
    }
    g_svc.sweep_angle_rad = 0.0f;
    g_svc.pwm_fault = 0;
    if (g_svc.status == LUNA_SVC_HW_ERROR && !g_svc.pot_fault) {
        g_svc.status = LUNA_SVC_NO_SIGNAL;
        g_svc.quality = MEASUREMENT_UNAVAILABLE;
    }
    return 1;
}

int luna_service_set_servo_angle(float angle_rad)
{
    if (!g_svc.initialized) {
        return 0;
    }
    float half_max = g_svc.settings.max_arc_rad * 0.5f;
    if (!isfinite(angle_rad) || angle_rad < -half_max || angle_rad > half_max) {
        return 0;
    }

    g_svc.sweeping = 0;
    g_svc.sweep_clock_armed = 0;

    uint32_t pwm_us = angle_to_pwm_us(&g_svc.settings, angle_rad);
    if (!luna_servo_hw_write_pwm_us(pwm_us)) {
        g_svc.pwm_fault = 1;
        g_svc.status = LUNA_SVC_HW_ERROR;
        g_svc.quality = MEASUREMENT_READ_ERROR;
        luna_point_buffer_clear(&g_svc.point_buf);
        g_svc.has_pushed_point = 0;
        return 0;
    }
    g_svc.sweep_angle_rad = angle_rad;
    g_svc.pwm_fault = 0;
    if (g_svc.status == LUNA_SVC_HW_ERROR && !g_svc.pot_fault) {
        g_svc.status = LUNA_SVC_NO_SIGNAL;
        g_svc.quality = MEASUREMENT_UNAVAILABLE;
    }
    return 1;
}

int luna_service_get_angle_limits(float *min_angle_rad, float *max_angle_rad)
{
    if (!g_svc.initialized || min_angle_rad == NULL || max_angle_rad == NULL) {
        return 0;
    }
    float half_max = g_svc.settings.max_arc_rad * 0.5f;
    *min_angle_rad = -half_max;
    *max_angle_rad = half_max;
    return 1;
}
