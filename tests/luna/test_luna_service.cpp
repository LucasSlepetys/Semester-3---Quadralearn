/*
 * Integration unit tests for luna_service.cpp using mock_luna_hw.cpp.
 * Verifies fail-closed defaults, settings validation, UART/ADC/PWM fault handling,
 * open-space/out-of-range liveness, IMU gating, sweep startup safety & bounce,
 * delay-compensated sweeping projection, bounded UART drain, and snapshot semantics.
 */
#include "test_common.h"

static bool test_service_uninitialized_and_default_settings_fail_closed(void)
{
    mock_luna_hw_reset();

    /* Default settings must be fail-closed (-1 GPIOs) and rejected on initialize. */
    LunaSettings def = luna_settings_default();
    TEST_ASSERT(def.uart_num == 1);
    TEST_ASSERT(def.uart_rx_gpio == -1);
    TEST_ASSERT(def.servo_pwm_gpio == -1);
    TEST_ASSERT(def.servo_pot_gpio == -1);
    TEST_ASSERT(def.max_sensor_age_us == 250000ULL);
    TEST_ASSERT(def.max_point_age_us == 500000ULL);
    TEST_ASSERT(def.min_point_interval_us == 40000ULL);
    TEST_ASSERT(luna_service_initialize(&def) == 0);

    LunaSnapshot snap;
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_UNINITIALIZED);
    TEST_ASSERT(snap.quality == MEASUREMENT_UNAVAILABLE);
    TEST_ASSERT(isnan(snap.servo_angle_rad));
    TEST_ASSERT(snap.sweeping == 0);
    TEST_ASSERT(snap.point_count == 0U);

    /* Control calls must fail safely while uninitialized. */
    float lo = 0.0f;
    float hi = 0.0f;
    LunaPoint pts[4];
    TEST_ASSERT(luna_service_start_sweep() == 0);
    TEST_ASSERT(luna_service_stop_sweep() == 0);
    TEST_ASSERT(luna_service_set_servo_angle(0.0f) == 0);
    TEST_ASSERT(luna_service_get_angle_limits(&lo, &hi) == 0);
    TEST_ASSERT(luna_service_take_points(pts, 4U) == 0U);

    return true;
}

static bool test_service_settings_and_hw_init_validation(void)
{
    mock_luna_hw_reset();

    TEST_ASSERT(luna_service_initialize(NULL) == 0);

    /* Reject UART0 (RPi) and UART2 (BNO085 IMU) and invalid UART numbers. */
    LunaSettings s = test_make_valid_settings();
    s.uart_num = 0;
    TEST_ASSERT(luna_service_initialize(&s) == 0);
    s.uart_num = 2;
    TEST_ASSERT(luna_service_initialize(&s) == 0);
    s.uart_num = 3;
    TEST_ASSERT(luna_service_initialize(&s) == 0);

    /* Reject duplicate GPIOs and invalid ESP32-S3 pins (25 = absent, 34 = Octal PSRAM, 49 = OOB). */
    s = test_make_valid_settings();
    s.servo_pwm_gpio = s.uart_rx_gpio;
    TEST_ASSERT(luna_service_initialize(&s) == 0);

    s = test_make_valid_settings();
    s.servo_pwm_gpio = 25;
    TEST_ASSERT(luna_service_initialize(&s) == 0);

    s = test_make_valid_settings();
    s.servo_pot_gpio = 34;
    TEST_ASSERT(luna_service_initialize(&s) == 0);

    s = test_make_valid_settings();
    s.uart_rx_gpio = 49;
    TEST_ASSERT(luna_service_initialize(&s) == 0);

    /* Reject invalid LEDC channel/timer, delay > 190ms, bad range/calib/UART chunk bounds. */
    s = test_make_valid_settings();
    s.servo_ledc_channel = 8;
    TEST_ASSERT(luna_service_initialize(&s) == 0);

    s = test_make_valid_settings();
    s.servo_ledc_timer = 4;
    TEST_ASSERT(luna_service_initialize(&s) == 0);

    s = test_make_valid_settings();
    s.delay_us = 190001ULL;
    TEST_ASSERT(luna_service_initialize(&s) == 0);

    s = test_make_valid_settings();
    s.rad_per_v = 0.0f;
    TEST_ASSERT(luna_service_initialize(&s) == 0);

    s = test_make_valid_settings();
    s.max_uart_bytes_per_update = 0U;
    TEST_ASSERT(luna_service_initialize(&s) == 0);

    s = test_make_valid_settings();
    s.max_point_age_us = 0ULL;
    TEST_ASSERT(luna_service_initialize(&s) == 0);

    s = test_make_valid_settings();
    s.home_pwm_us = 3000.0f;
    TEST_ASSERT(luna_service_initialize(&s) == 0);

    /* Reject non-ADC ESP32-S3 pot GPIO (48), zero us_per_v, excessive baud (>5M), excessive max_arc_rad (>2*PI). */
    s = test_make_valid_settings();
    s.servo_pot_gpio = 48;
    TEST_ASSERT(luna_service_initialize(&s) == 0);

    s = test_make_valid_settings();
    s.us_per_v = 0.0f;
    TEST_ASSERT(luna_service_initialize(&s) == 0);

    s = test_make_valid_settings();
    s.uart_baud = 5000001U;
    TEST_ASSERT(luna_service_initialize(&s) == 0);

    s = test_make_valid_settings();
    s.max_arc_rad = 7.0f;
    TEST_ASSERT(luna_service_initialize(&s) == 0);

    /* Re-init failure cleanly deinitializes both UART and servo hardware. */
    mock_luna_hw_reset();
    s = test_make_valid_settings();
    TEST_ASSERT(luna_service_initialize(&s) == 1);
    TEST_ASSERT(mock_uart_is_initialized() == 1);
    TEST_ASSERT(mock_servo_is_initialized() == 1);
    s.uart_rx_gpio = -1;
    TEST_ASSERT(luna_service_initialize(&s) == 0);
    TEST_ASSERT(mock_uart_is_initialized() == 0);
    TEST_ASSERT(mock_servo_is_initialized() == 0);

    /* UART init failure -> HW_ERROR / READ_ERROR. */
    mock_luna_hw_reset();
    mock_uart_set_init_fail(1);
    s = test_make_valid_settings();
    TEST_ASSERT(luna_service_initialize(&s) == 0);
    LunaSnapshot snap;
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_HW_ERROR);
    TEST_ASSERT(snap.quality == MEASUREMENT_READ_ERROR);

    /* Servo HW init failure after UART init -> HW_ERROR and UART cleanly deinitialized. */
    mock_luna_hw_reset();
    mock_servo_set_init_fail(1);
    TEST_ASSERT(luna_service_initialize(&s) == 0);
    TEST_ASSERT(mock_uart_is_initialized() == 0);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_HW_ERROR);
    TEST_ASSERT(snap.quality == MEASUREMENT_READ_ERROR);

    /* Valid settings succeed and start with sweeping = 0 and home PWM = 1500 us. */
    mock_luna_hw_reset();
    TEST_ASSERT(luna_service_initialize(&s) == 1);
    TEST_ASSERT(mock_servo_last_pwm_us() == 1500U);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_NO_SIGNAL);
    TEST_ASSERT(snap.quality == MEASUREMENT_UNAVAILABLE);
    TEST_ASSERT(snap.sweeping == 0);

    return true;
}

static bool test_service_disconnected_and_staleness(void)
{
    mock_luna_hw_reset();
    LunaSettings s = test_make_valid_settings();
    TEST_ASSERT(luna_service_initialize(&s) == 1);

    ImuSnapshot imu = test_make_imu(0.0, 0.0, 1000000ULL);
    LocomotionStatus walk = test_make_walking(0.15, true);

    /* No TF-Luna bytes -> NO_SIGNAL / UNAVAILABLE (never valid zero points). */
    luna_service_update(&imu, &walk, 1000000ULL);
    LunaSnapshot snap;
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_NO_SIGNAL);
    TEST_ASSERT(snap.quality == MEASUREMENT_UNAVAILABLE);
    TEST_ASSERT(snap.point_count == 0U);
    TEST_ASSERT_NEAR(snap.servo_angle_rad, 0.0, 1e-6);

    /* Feed valid obstacle packet -> OK / VALID with 1 point. */
    mock_uart_push_packet(100U, 1000U, 0);
    luna_service_update(&imu, &walk, 1010000ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.sampled_at_us == 1010000ULL);
    TEST_ASSERT(snap.point_count == 1U);
    TEST_ASSERT(snap.rx_frames_ok == 1U);
    TEST_ASSERT(snap.rx_checksum_errors == 0U);

    /* Exact max_sensor_age_us (250000 us) later -> still fresh and valid. */
    imu = test_make_imu(0.0, 0.0, 1260000ULL);
    luna_service_update(&imu, &walk, 1260000ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.sampled_at_us == 1010000ULL);
    TEST_ASSERT(snap.point_count == 1U);

    /* 1 us past max_sensor_age_us -> stale: NO_SIGNAL / UNAVAILABLE, points cleared, original timestamp preserved. */
    imu = test_make_imu(0.0, 0.0, 1260001ULL);
    luna_service_update(&imu, &walk, 1260001ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_NO_SIGNAL);
    TEST_ASSERT(snap.quality == MEASUREMENT_UNAVAILABLE);
    TEST_ASSERT(snap.sampled_at_us == 1010000ULL);
    TEST_ASSERT(snap.point_count == 0U);

    return true;
}

static bool test_service_open_space_and_out_of_range_liveness(void)
{
    mock_luna_hw_reset();
    LunaSettings s = test_make_valid_settings();
    TEST_ASSERT(luna_service_initialize(&s) == 1);

    LocomotionStatus walk = test_make_walking(0.15, true);
    LunaSnapshot snap;

    /* 1. Open-space packet (dist = 0 cm, strength = 0) with valid header + checksum:
     * must refresh sampled_at_us and report LUNA_SVC_OK / MEASUREMENT_VALID with 0 points!
     */
    uint64_t t = 500000ULL;
    ImuSnapshot imu = test_make_imu(0.0, 0.0, t);
    mock_uart_push_packet(0U, 0U, 0);
    luna_service_update(&imu, &walk, t);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.sampled_at_us == t);
    TEST_ASSERT(snap.point_count == 0U);
    TEST_ASSERT(snap.rx_frames_ok == 1U);
    TEST_ASSERT(snap.rx_checksum_errors == 0U);

    /* 2. Too-far packet (9.50 m > 8.00 m) refreshes liveness without pushing a point. */
    t = 700000ULL;
    imu = test_make_imu(0.0, 0.0, t);
    mock_uart_push_packet(950U, 500U, 0);
    luna_service_update(&imu, &walk, t);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.sampled_at_us == t);
    TEST_ASSERT(snap.point_count == 0U);
    TEST_ASSERT(snap.rx_frames_ok == 2U);

    /* 3. Too-close (0.10 m) and weak-strength (50) and saturated (65535) packets refresh liveness without pushing points. */
    t = 900000ULL;
    imu = test_make_imu(0.0, 0.0, t);
    mock_uart_push_packet(10U, 500U, 0);
    mock_uart_push_packet(150U, 50U, 0);
    mock_uart_push_packet(150U, 65535U, 0);
    luna_service_update(&imu, &walk, t);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.sampled_at_us == t);
    TEST_ASSERT(snap.point_count == 0U);
    TEST_ASSERT(snap.rx_frames_ok == 5U);

    /* 4. Floor hit (in-range 1.00 m, strong 800, steep nose-down pitch +0.25 rad) refreshes liveness with 0 points. */
    t = 1100000ULL;
    imu = test_make_imu(0.0, 0.25, t);
    mock_uart_push_packet(100U, 800U, 0);
    luna_service_update(&imu, &walk, t);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.sampled_at_us == t);
    TEST_ASSERT(snap.point_count == 0U);
    TEST_ASSERT(snap.rx_frames_ok == 6U);

    /* 5. Valid obstacle packet pushes 1 point; subsequent open-space packet refreshes timestamp without erasing it. */
    t = 1200000ULL;
    imu = test_make_imu(0.0, 0.0, t);
    mock_uart_push_packet(120U, 800U, 0);
    luna_service_update(&imu, &walk, t);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.point_count == 1U);

    t = 1300000ULL;
    imu = test_make_imu(0.0, 0.0, t);
    mock_uart_push_packet(0U, 0U, 0);
    luna_service_update(&imu, &walk, t);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.sampled_at_us == t);
    TEST_ASSERT(snap.point_count == 1U);
    TEST_ASSERT(snap.rx_frames_ok == 8U);

    /* 5b. Between max_sensor_age_us (250 ms) and max_point_age_us (500 ms) under open-space packets,
     * the buffered obstacle survives 115200-baud poll gaps; once > max_point_age_us passes it expires
     * (no ghost point!), while the service remains LUNA_SVC_OK / MEASUREMENT_VALID with 0 points!
     */
    t = 1460000ULL; /* 260 ms after the 1.20 s obstacle point, 160 ms after 1.30 s open-space packet */
    imu = test_make_imu(0.0, 0.0, t);
    mock_uart_push_packet(0U, 0U, 0);
    luna_service_update(&imu, &walk, t);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.sampled_at_us == t);
    TEST_ASSERT(snap.point_count == 1U);
    TEST_ASSERT(snap.rx_frames_ok == 9U);

    t = 1700001ULL; /* 500.001 ms after the 1.20 s obstacle point, 240.001 ms after 1.46 s open-space packet */
    imu = test_make_imu(0.0, 0.0, t);
    mock_uart_push_packet(0U, 0U, 0);
    luna_service_update(&imu, &walk, t);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.sampled_at_us == t);
    TEST_ASSERT(snap.point_count == 0U);
    TEST_ASSERT(snap.rx_frames_ok == 10U);

    /* 6. Bad checksum packet does NOT refresh liveness; after max_sensor_age_us it goes NO_SIGNAL. */
    t = 2000000ULL;
    imu = test_make_imu(0.0, 0.0, t);
    mock_uart_push_packet(120U, 800U, 1);
    luna_service_update(&imu, &walk, t);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_NO_SIGNAL);
    TEST_ASSERT(snap.quality == MEASUREMENT_UNAVAILABLE);
    TEST_ASSERT(snap.rx_checksum_errors == 1U);
    TEST_ASSERT(snap.point_count == 0U);

    return true;
}

static bool test_service_imu_gating_and_body_height_fallback(void)
{
    mock_luna_hw_reset();
    LunaSettings s = test_make_valid_settings();
    TEST_ASSERT(luna_service_initialize(&s) == 1);

    LocomotionStatus walk = test_make_walking(0.15, true);
    LunaSnapshot snap;

    /* Valid TF-Luna packet with NULL IMU -> IMU_UNAVAILABLE / UNAVAILABLE. */
    mock_uart_push_packet(100U, 800U, 0);
    luna_service_update(NULL, &walk, 100000ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_IMU_UNAVAILABLE);
    TEST_ASSERT(snap.quality == MEASUREMENT_UNAVAILABLE);
    TEST_ASSERT(snap.point_count == 0U);

    /* Invalid roll quality -> IMU_UNAVAILABLE. */
    ImuSnapshot imu = test_make_imu(0.0, 0.0, 150000ULL);
    imu.roll.quality = MEASUREMENT_READ_ERROR;
    mock_uart_push_packet(100U, 800U, 0);
    luna_service_update(&imu, &walk, 150000ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_IMU_UNAVAILABLE);
    TEST_ASSERT(snap.quality == MEASUREMENT_UNAVAILABLE);

    /* Stale IMU (age > 250 ms) -> IMU_UNAVAILABLE. */
    imu = test_make_imu(0.0, 0.0, 100000ULL);
    mock_uart_push_packet(100U, 800U, 0);
    luna_service_update(&imu, &walk, 400000ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_IMU_UNAVAILABLE);
    TEST_ASSERT(snap.quality == MEASUREMENT_UNAVAILABLE);

    /* Non-finite pitch -> IMU_UNAVAILABLE. */
    imu = test_make_imu(0.0, test_make_nan(), 450000ULL);
    mock_uart_push_packet(100U, 800U, 0);
    luna_service_update(&imu, &walk, 450000ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_IMU_UNAVAILABLE);
    TEST_ASSERT(snap.quality == MEASUREMENT_UNAVAILABLE);

    /* Valid IMU with planned_posture_valid = true and low height (0.02 m) rejects level beam as floor (0.02 + 0.000042 <= 0.03). */
    imu = test_make_imu(0.0, 0.0, 500000ULL);
    LocomotionStatus low_walk = test_make_walking(0.02, true);
    mock_uart_push_packet(100U, 800U, 0);
    luna_service_update(&imu, &low_walk, 500000ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.point_count == 0U);

    /* With walking == NULL (fallback to default_body_height_m = 0.15 m), same packet is accepted as obstacle. */
    imu = test_make_imu(0.0, 0.0, 550000ULL);
    mock_uart_push_packet(100U, 800U, 0);
    luna_service_update(&imu, NULL, 550000ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.point_count == 1U);

    return true;
}

static bool test_service_sweep_startup_safety_and_bounce(void)
{
    mock_luna_hw_reset();
    LunaSettings s = test_make_valid_settings();
    TEST_ASSERT(luna_service_initialize(&s) == 1);

    LunaSnapshot snap;
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.sweeping == 0);
    TEST_ASSERT(mock_servo_last_pwm_us() == 1500U);

    /* Idle for 10 full seconds: sweeping stays 0 and PWM must not move from home (1500 us). */
    LocomotionStatus walk = test_make_walking(0.15, true);
    for (uint64_t t = 0ULL; t <= 10000000ULL; t += 20000ULL) {
        ImuSnapshot imu = test_make_imu(0.0, 0.0, t);
        luna_service_update(&imu, &walk, t);
    }
    TEST_ASSERT(mock_servo_last_pwm_us() == 1500U);
    uint32_t writes_before_start = mock_servo_pwm_write_count();

    /* Start sweeping after 10 seconds idle: first update must anchor timestamp with ZERO jump! */
    TEST_ASSERT(luna_service_start_sweep() == 1);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.sweeping == 1);

    uint64_t t_anchor = 10010000ULL;
    ImuSnapshot imu = test_make_imu(0.0, 0.0, t_anchor);
    luna_service_update(&imu, &walk, t_anchor);
    TEST_ASSERT(mock_servo_pwm_write_count() == writes_before_start);
    TEST_ASSERT(mock_servo_last_pwm_us() == 1500U);

    /* Next update +20 ms later: advances by exactly one 20 ms step (not 10 s!).
     * Expected angle = (arc_rad / sec_per_sweep) * 0.02 = (PI/2 / 1.5) * 0.02 = 0.020944 rad.
     * Expected PWM = 1500 + 0.020944 * (1000 / 1.57) = 1513.34 -> 1513 us.
     */
    uint64_t t_step1 = t_anchor + 20000ULL;
    imu = test_make_imu(0.0, 0.0, t_step1);
    luna_service_update(&imu, &walk, t_step1);
    TEST_ASSERT(mock_servo_pwm_write_count() == writes_before_start + 1U);
    uint32_t pwm1 = mock_servo_last_pwm_us();
    TEST_ASSERT(pwm1 >= 1512U && pwm1 <= 1515U);

    /* Simulate a 500 ms loop stall while sweeping (dt > 100 ms): must skip step without jumping! */
    uint64_t t_stall = t_step1 + 500000ULL;
    imu = test_make_imu(0.0, 0.0, t_stall);
    luna_service_update(&imu, &walk, t_stall);
    TEST_ASSERT(mock_servo_last_pwm_us() == pwm1);

    /* Run full sweep cycle (~3.5 s at 20 ms steps) and confirm PWM bounces smoothly within expected arc bounds. */
    uint32_t min_pwm = 2500U;
    uint32_t max_pwm = 500U;
    uint64_t t_cur = t_stall;
    for (int step = 0; step < 180; ++step) {
        t_cur += 20000ULL;
        imu = test_make_imu(0.0, 0.0, t_cur);
        luna_service_update(&imu, &walk, t_cur);
        uint32_t p = mock_servo_last_pwm_us();
        if (p < min_pwm) {
            min_pwm = p;
        }
        if (p > max_pwm) {
            max_pwm = p;
        }
    }
    /* +/- PI/4 rad = +/- 0.7854 rad -> +/- 500.25 us around 1500 us -> [1000, 2000] us. */
    TEST_ASSERT(min_pwm >= 998U && min_pwm <= 1005U);
    TEST_ASSERT(max_pwm >= 1995U && max_pwm <= 2002U);

    /* Stop sweep: resets to home (1500 us), idle 5 s, restart -> anchors safely again with zero jump. */
    TEST_ASSERT(luna_service_stop_sweep() == 1);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.sweeping == 0);
    TEST_ASSERT(mock_servo_last_pwm_us() == 1500U);

    t_cur += 5000000ULL;
    TEST_ASSERT(luna_service_start_sweep() == 1);
    imu = test_make_imu(0.0, 0.0, t_cur);
    luna_service_update(&imu, &walk, t_cur);
    TEST_ASSERT(mock_servo_last_pwm_us() == 1500U);

    t_cur += 20000ULL;
    imu = test_make_imu(0.0, 0.0, t_cur);
    luna_service_update(&imu, &walk, t_cur);
    TEST_ASSERT(mock_servo_last_pwm_us() == pwm1);

    return true;
}

static bool test_service_delay_compensated_projection_while_sweeping(void)
{
    mock_luna_hw_reset();
    LunaSettings s = test_make_valid_settings();
    s.delay_us = 50000ULL; /* 50 ms lag compensation */
    TEST_ASSERT(luna_service_initialize(&s) == 1);

    LocomotionStatus walk = test_make_walking(0.15, true);

    /* Advance pot angle linearly from 0.0 rad at t=0 ms to 1.0 rad at t=100 ms (0.1 rad per 10 ms). */
    for (uint32_t k = 0U; k <= 10U; ++k) {
        uint64_t t = (uint64_t)k * 10000ULL;
        float angle_rad = 0.1f * (float)k;
        float pot_v = s.home_v + (angle_rad / s.rad_per_v);
        mock_servo_set_pot_v(pot_v);

        if (k == 10U) {
            /* Packet arrives at t=100 ms -> delay_us=50 ms means beam fired at t=50 ms (angle = 0.5 rad). */
            mock_uart_push_packet(100U, 1000U, 0);
        }
        ImuSnapshot imu = test_make_imu(0.0, 0.0, t);
        luna_service_update(&imu, &walk, t);
    }

    LunaSnapshot snap;
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.point_count == 1U);
    TEST_ASSERT_NEAR(snap.servo_angle_rad, 1.0, 1e-4);

    float exp_x = 0.0f;
    float exp_y = 0.0f;
    TEST_ASSERT(luna_project_point(&s, 1.0f, 0.5f, 0.0f, 0.0f, 0.15f, &exp_x, &exp_y, NULL) == 1);
    TEST_ASSERT_NEAR(snap.points[0].x_m, exp_x, 1e-4);
    TEST_ASSERT_NEAR(snap.points[0].y_m, exp_y, 1e-4);

    return true;
}

static bool test_service_adc_and_pwm_failure_and_recovery(void)
{
    mock_luna_hw_reset();
    LunaSettings s = test_make_valid_settings();
    TEST_ASSERT(luna_service_initialize(&s) == 1);

    LocomotionStatus walk = test_make_walking(0.15, true);
    ImuSnapshot imu = test_make_imu(0.0, 0.0, 100000ULL);
    mock_uart_push_packet(100U, 800U, 0);
    luna_service_update(&imu, &walk, 100000ULL);

    LunaSnapshot snap;
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.point_count == 1U);

    /* Inject ADC failure on next pot sample tick (+10 ms): reports HW_ERROR / READ_ERROR, clears points, servo_angle_rad = NAN. */
    mock_servo_set_pot_fail(1);
    mock_uart_push_packet(120U, 800U, 0);
    imu = test_make_imu(0.0, 0.0, 110000ULL);
    luna_service_update(&imu, &walk, 110000ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_HW_ERROR);
    TEST_ASSERT(snap.quality == MEASUREMENT_READ_ERROR);
    TEST_ASSERT(isnan(snap.servo_angle_rad));
    TEST_ASSERT(snap.point_count == 0U);
    TEST_ASSERT(snap.rx_frames_ok == 2U); /* UART was still drained cleanly */

    /* Recover ADC on next pot sample tick (+10 ms) -> service recovers cleanly. */
    mock_servo_set_pot_fail(0);
    mock_uart_push_packet(130U, 800U, 0);
    imu = test_make_imu(0.0, 0.0, 120000ULL);
    luna_service_update(&imu, &walk, 120000ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT_NEAR(snap.servo_angle_rad, 0.0, 1e-6);
    TEST_ASSERT(snap.point_count == 1U);

    /* Inject PWM failure on set_servo_angle -> returns 0 and reports HW_ERROR / READ_ERROR. */
    mock_servo_set_pwm_fail(1);
    TEST_ASSERT(luna_service_set_servo_angle(0.2f) == 0);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_HW_ERROR);
    TEST_ASSERT(snap.quality == MEASUREMENT_READ_ERROR);

    /* Recovery via set_servo_angle clears HW_ERROR immediately (even before next update()). */
    mock_servo_set_pwm_fail(0);
    TEST_ASSERT(luna_service_set_servo_angle(0.2f) == 1);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status != LUNA_SVC_HW_ERROR);
    TEST_ASSERT(snap.quality != MEASUREMENT_READ_ERROR);

    /* Subsequent update with fresh RX & IMU restores LUNA_SVC_OK / MEASUREMENT_VALID. */
    mock_uart_push_packet(140U, 800U, 0);
    imu = test_make_imu(0.0, 0.0, 130000ULL);
    luna_service_update(&imu, &walk, 130000ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.point_count == 1U);

    /* Same recovery check for stop_sweep() after PWM failure. */
    mock_servo_set_pwm_fail(1);
    TEST_ASSERT(luna_service_stop_sweep() == 0);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_HW_ERROR);
    mock_servo_set_pwm_fail(0);
    TEST_ASSERT(luna_service_stop_sweep() == 1);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status != LUNA_SVC_HW_ERROR);

    return true;
}

static bool test_service_snapshot_nondestructive_take_and_bounded_uart(void)
{
    mock_luna_hw_reset();
    LunaSettings s = test_make_valid_settings();
    s.max_uart_bytes_per_update = 64U;
    s.min_point_interval_us = 0ULL; /* Disabled so all 10 rapid burst frames emit points. */
    TEST_ASSERT(luna_service_initialize(&s) == 1);

    /* Queue 10 valid 9-byte packets = 90 bytes (> 64-byte per-update cap). */
    for (uint16_t i = 0U; i < 10U; ++i) {
        mock_uart_push_packet((uint16_t)(100U + i * 10U), 900U, 0);
    }
    TEST_ASSERT(mock_uart_remaining_bytes() == 90U);

    LocomotionStatus walk = test_make_walking(0.15, true);
    ImuSnapshot imu = test_make_imu(0.0, 0.0, 200000ULL);

    /* Tick 1: reads at most 64 bytes -> 7 complete frames (63 bytes) + 1 byte buffered in parser; 26 bytes left in UART. */
    luna_service_update(&imu, &walk, 200000ULL);
    TEST_ASSERT(mock_uart_last_max_read() == 64U);
    TEST_ASSERT(mock_uart_remaining_bytes() == 26U);

    LunaSnapshot snap1;
    LunaSnapshot snap2;
    luna_service_get_snapshot(&snap1);
    luna_service_get_snapshot(&snap2);
    TEST_ASSERT(snap1.point_count == 7U);
    TEST_ASSERT(snap2.point_count == 7U); /* Strictly non-destructive! */

    /* Tick 2: finishes remaining 26 bytes -> 3 more frames (total 10 points). */
    imu = test_make_imu(0.0, 0.0, 205000ULL);
    luna_service_update(&imu, &walk, 205000ULL);
    TEST_ASSERT(mock_uart_remaining_bytes() == 0U);
    luna_service_get_snapshot(&snap1);
    TEST_ASSERT(snap1.point_count == 10U);
    TEST_ASSERT(snap1.rx_frames_ok == 10U);

    /* Take points drains all 10 points oldest-to-newest while preserving VALID status. */
    LunaPoint taken[LUNA_MAX_POINTS];
    uint32_t n = luna_service_take_points(taken, (uint32_t)LUNA_MAX_POINTS);
    TEST_ASSERT(n == 10U);
    for (uint32_t i = 1U; i < n; ++i) {
        TEST_ASSERT(taken[i].x_m > taken[i - 1U].x_m);
    }

    /* Subsequent snapshot & take see 0 points, still VALID / OK. */
    luna_service_get_snapshot(&snap2);
    TEST_ASSERT(snap2.status == LUNA_SVC_OK);
    TEST_ASSERT(snap2.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap2.point_count == 0U);
    TEST_ASSERT(luna_service_take_points(taken, (uint32_t)LUNA_MAX_POINTS) == 0U);

    return true;
}

static bool test_service_set_servo_angle_bounds_and_pwm_clamping(void)
{
    mock_luna_hw_reset();
    LunaSettings s = test_make_valid_settings();
    /* Steep slope to exercise [500, 2500] us PWM clamping inside valid angle bounds. */
    s.us_per_v = 4000.0f;
    TEST_ASSERT(luna_service_initialize(&s) == 1);

    float min_rad = 0.0f;
    float max_rad = 0.0f;
    TEST_ASSERT(luna_service_get_angle_limits(&min_rad, &max_rad) == 1);
    TEST_ASSERT_NEAR(min_rad, -s.max_arc_rad * 0.5, 1e-6);
    TEST_ASSERT_NEAR(max_rad, s.max_arc_rad * 0.5, 1e-6);

    TEST_ASSERT(luna_service_start_sweep() == 1);

    /* Invalid / out-of-bounds angles rejected without stopping sweep. */
    TEST_ASSERT(luna_service_set_servo_angle((float)test_make_nan()) == 0);
    TEST_ASSERT(luna_service_set_servo_angle((float)test_make_inf()) == 0);
    TEST_ASSERT(luna_service_set_servo_angle(max_rad + 0.01f) == 0);
    TEST_ASSERT(luna_service_set_servo_angle(min_rad - 0.01f) == 0);
    LunaSnapshot snap;
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.sweeping == 1);

    /* Valid extreme positive angle clamps PWM to 2500 us and stops sweep. */
    TEST_ASSERT(luna_service_set_servo_angle(max_rad) == 1);
    TEST_ASSERT(mock_servo_last_pwm_us() == 2500U);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.sweeping == 0);

    /* Valid extreme negative angle clamps PWM to 500 us. */
    TEST_ASSERT(luna_service_set_servo_angle(min_rad) == 1);
    TEST_ASSERT(mock_servo_last_pwm_us() == 500U);

    return true;
}

static bool test_service_edge_cases_nonmonotonic_early_boot_and_outside_arc_sweep(void)
{
    /* 1. Early-boot now_us < delay_us must clamp target_time_us to 0 without unsigned underflow. */
    mock_luna_hw_reset();
    LunaSettings s = test_make_valid_settings();
    s.delay_us = 100000ULL;
    TEST_ASSERT(luna_service_initialize(&s) == 1);

    LocomotionStatus walk = test_make_walking(0.15, true);
    ImuSnapshot imu = test_make_imu(0.0, 0.0, 20000ULL);
    mock_servo_set_pot_v(s.home_v);
    mock_uart_push_packet(100U, 900U, 0);
    luna_service_update(&imu, &walk, 20000ULL);
    LunaSnapshot snap;
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.point_count == 1U);

    /* 2. Non-monotonic clock jump backwards must re-anchor pot sampling rather than freezing it. */
    uint32_t reads_before = mock_servo_pot_read_count();
    mock_servo_set_pot_v(s.home_v + (0.3f / s.rad_per_v));
    imu = test_make_imu(0.0, 0.0, 5000ULL);
    luna_service_update(&imu, &walk, 5000ULL);
    TEST_ASSERT(mock_servo_pot_read_count() == reads_before + 1U);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT_NEAR(snap.servo_angle_rad, 0.3, 1e-4);

    /* Subsequent monotonic +10 ms tick continues sampling normally. */
    mock_servo_set_pot_v(s.home_v + (0.4f / s.rad_per_v));
    imu = test_make_imu(0.0, 0.0, 15000ULL);
    luna_service_update(&imu, &walk, 15000ULL);
    TEST_ASSERT(mock_servo_pot_read_count() == reads_before + 2U);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT_NEAR(snap.servo_angle_rad, 0.4, 1e-4);

    /* 3. Start sweep from exact +half_arc: first step moves strictly inward (PWM decreases immediately). */
    mock_luna_hw_reset();
    s = test_make_valid_settings();
    TEST_ASSERT(luna_service_initialize(&s) == 1);
    float half_arc = s.arc_rad * 0.5f;
    TEST_ASSERT(luna_service_set_servo_angle(half_arc) == 1);
    uint32_t pwm_at_edge = mock_servo_last_pwm_us();
    TEST_ASSERT(luna_service_start_sweep() == 1);
    imu = test_make_imu(0.0, 0.0, 100000ULL);
    luna_service_update(&imu, &walk, 100000ULL); /* anchor */
    TEST_ASSERT(mock_servo_last_pwm_us() == pwm_at_edge);
    imu = test_make_imu(0.0, 0.0, 120000ULL);
    luna_service_update(&imu, &walk, 120000ULL); /* first step inward */
    TEST_ASSERT(mock_servo_last_pwm_us() < pwm_at_edge);

    /* 4. Start sweep from outside arc_rad (+1.4 rad > PI/4, inside max_arc_rad/2 = PI/2):
     * must ramp smoothly back inward step-by-step without jumping directly to half_arc!
     */
    TEST_ASSERT(luna_service_set_servo_angle(1.4f) == 1);
    uint32_t pwm_outside = mock_servo_last_pwm_us();
    TEST_ASSERT(pwm_outside > pwm_at_edge + 300U);
    TEST_ASSERT(luna_service_start_sweep() == 1);
    imu = test_make_imu(0.0, 0.0, 200000ULL);
    luna_service_update(&imu, &walk, 200000ULL); /* anchor */
    imu = test_make_imu(0.0, 0.0, 220000ULL);
    luna_service_update(&imu, &walk, 220000ULL); /* 1 smooth 20 ms step inward */
    uint32_t pwm_after_1step = mock_servo_last_pwm_us();
    TEST_ASSERT(pwm_after_1step < pwm_outside);
    TEST_ASSERT((pwm_outside - pwm_after_1step) <= 20U); /* Smooth ~13 us step, NOT a ~390 us jump */

    /* 5. Huge sweep_step_period_us near UINT64_MAX/2 must not overflow max_dt_us. */
    mock_luna_hw_reset();
    s = test_make_valid_settings();
    s.sweep_step_period_us = (~((uint64_t)0ULL)) / 2ULL;
    TEST_ASSERT(luna_service_initialize(&s) == 1);
    TEST_ASSERT(luna_service_start_sweep() == 1);
    imu = test_make_imu(0.0, 0.0, 1000ULL);
    luna_service_update(&imu, &walk, 1000ULL);
    imu = test_make_imu(0.0, 0.0, 21000ULL);
    luna_service_update(&imu, &walk, 21000ULL);
    TEST_ASSERT(mock_servo_last_pwm_us() == 1500U);

    return true;
}

static bool test_service_point_decimation_and_liveness(void)
{
    mock_luna_hw_reset();
    LunaSettings s = test_make_valid_settings();
    TEST_ASSERT(s.min_point_interval_us == 40000ULL);
    TEST_ASSERT(luna_service_initialize(&s) == 1);

    LocomotionStatus walk = test_make_walking(0.15, true);
    LunaSnapshot snap;

    /* 1. Feed 9 obstacle frames at 10 ms spacing (100..180 ms):
     *    only t=100, 140, 180 ms push points (25 Hz), while every frame refreshes liveness.
     */
    for (uint32_t i = 0U; i < 9U; ++i) {
        uint64_t t = 100000ULL + (uint64_t)i * 10000ULL;
        ImuSnapshot imu = test_make_imu(0.0, 0.0, t);
        mock_uart_push_packet((uint16_t)(100U + i * 10U), 1000U, 0);
        luna_service_update(&imu, &walk, t);
        luna_service_get_snapshot(&snap);
        TEST_ASSERT(snap.status == LUNA_SVC_OK);
        TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
        TEST_ASSERT(snap.sampled_at_us == t);
        TEST_ASSERT(snap.rx_frames_ok == i + 1U);
    }
    TEST_ASSERT(snap.point_count == 3U);
    TEST_ASSERT(snap.points[0].sampled_at_us == 100000ULL);
    TEST_ASSERT(snap.points[1].sampled_at_us == 140000ULL);
    TEST_ASSERT(snap.points[2].sampled_at_us == 180000ULL);

    /* Decimated frames still advance sampled_at_us and preserve VALID quality. */
    uint64_t t = 210000ULL;
    ImuSnapshot imu = test_make_imu(0.0, 0.0, t);
    mock_uart_push_packet(200U, 1000U, 0);
    luna_service_update(&imu, &walk, t);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.sampled_at_us == 210000ULL);
    TEST_ASSERT(snap.point_count == 3U);
    TEST_ASSERT(snap.rx_frames_ok == 10U);

    /* 2. Floor-rejected frame at t=220 ms (40 ms after 180 ms) must NOT consume the decimation slot. */
    t = 220000ULL;
    imu = test_make_imu(0.0, 0.25, t); /* Steep nose-down -> floor rejection */
    mock_uart_push_packet(100U, 1000U, 0);
    luna_service_update(&imu, &walk, t);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.sampled_at_us == 220000ULL);
    TEST_ASSERT(snap.point_count == 3U);
    TEST_ASSERT(snap.rx_frames_ok == 11U);

    /* Obstacle at t=230 ms (only 10 ms after floor hit) emits immediately because slot was not wasted. */
    t = 230000ULL;
    imu = test_make_imu(0.0, 0.0, t);
    mock_uart_push_packet(150U, 1000U, 0);
    luna_service_update(&imu, &walk, t);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.point_count == 4U);
    TEST_ASSERT(snap.points[3].sampled_at_us == 230000ULL);

    /* 3. Non-monotonic backwards clock jump re-anchors decimation cleanly without freezing. */
    t = 50000ULL;
    imu = test_make_imu(0.0, 0.0, t);
    mock_uart_push_packet(160U, 1000U, 0);
    luna_service_update(&imu, &walk, t);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    /* Previous future-stamped points expired on backwards jump; new re-anchored point is emitted. */
    TEST_ASSERT(snap.point_count == 1U);
    TEST_ASSERT(snap.points[0].sampled_at_us == 50000ULL);

    /* Next frame +10 ms is decimated; +40 ms is emitted. */
    imu = test_make_imu(0.0, 0.0, 60000ULL);
    mock_uart_push_packet(170U, 1000U, 0);
    luna_service_update(&imu, &walk, 60000ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.point_count == 1U);

    imu = test_make_imu(0.0, 0.0, 90000ULL);
    mock_uart_push_packet(180U, 1000U, 0);
    luna_service_update(&imu, &walk, 90000ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.point_count == 2U);
    TEST_ASSERT(snap.points[1].sampled_at_us == 90000ULL);

    /* 4. min_point_interval_us = 0 disables decimation completely. */
    mock_luna_hw_reset();
    s = test_make_valid_settings();
    s.min_point_interval_us = 0ULL;
    TEST_ASSERT(luna_service_initialize(&s) == 1);
    for (uint32_t i = 0U; i < 4U; ++i) {
        uint64_t ts = 100000ULL + (uint64_t)i * 5000ULL;
        imu = test_make_imu(0.0, 0.0, ts);
        mock_uart_push_packet((uint16_t)(100U + i * 10U), 1000U, 0);
        luna_service_update(&imu, &walk, ts);
    }
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.point_count == 4U);

    return true;
}

static bool test_service_point_retention_window_across_poll_gap(void)
{
    mock_luna_hw_reset();
    LunaSettings s = test_make_valid_settings();
    TEST_ASSERT(s.max_sensor_age_us == 250000ULL);
    TEST_ASSERT(s.max_point_age_us == 500000ULL);
    TEST_ASSERT(luna_service_initialize(&s) == 1);

    LocomotionStatus walk = test_make_walking(0.15, true);
    LunaSnapshot snap;

    /* Push an obstacle at t = 1.000 s. */
    uint64_t t_obs = 1000000ULL;
    ImuSnapshot imu = test_make_imu(0.0, 0.0, t_obs);
    mock_uart_push_packet(120U, 1000U, 0);
    luna_service_update(&imu, &walk, t_obs);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.point_count == 1U);

    /* Keep TF-Luna & IMU fresh with open-space frames across a 380 ms poll gap (> 250 ms sensor age). */
    imu = test_make_imu(0.0, 0.0, 1200000ULL);
    mock_uart_push_packet(0U, 0U, 0);
    luna_service_update(&imu, &walk, 1200000ULL);

    imu = test_make_imu(0.0, 0.0, 1380000ULL);
    mock_uart_push_packet(0U, 0U, 0);
    luna_service_update(&imu, &walk, 1380000ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.point_count == 1U); /* Survived 380 ms poll gap! */

    /* Exact 500 ms boundary -> still retained. */
    imu = test_make_imu(0.0, 0.0, 1500000ULL);
    mock_uart_push_packet(0U, 0U, 0);
    luna_service_update(&imu, &walk, 1500000ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.point_count == 1U);

    /* 1 us past max_point_age_us (500001 us) -> point expires while sensor stays VALID/OK. */
    imu = test_make_imu(0.0, 0.0, 1500001ULL);
    mock_uart_push_packet(0U, 0U, 0);
    luna_service_update(&imu, &walk, 1500001ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_OK);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.point_count == 0U);

    /* Sensor liveness STILL fails closed at max_sensor_age_us (250 ms), NOT 500 ms. */
    imu = test_make_imu(0.0, 0.0, 2000000ULL);
    mock_uart_push_packet(120U, 1000U, 0);
    luna_service_update(&imu, &walk, 2000000ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.quality == MEASUREMENT_VALID);
    TEST_ASSERT(snap.point_count == 1U);

    imu = test_make_imu(0.0, 0.0, 2250001ULL);
    luna_service_update(&imu, &walk, 2250001ULL);
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.status == LUNA_SVC_NO_SIGNAL);
    TEST_ASSERT(snap.quality == MEASUREMENT_UNAVAILABLE);
    TEST_ASSERT(snap.point_count == 0U);

    return true;
}

void run_luna_service_tests(void)
{
    RUN_TEST(test_service_uninitialized_and_default_settings_fail_closed);
    RUN_TEST(test_service_settings_and_hw_init_validation);
    RUN_TEST(test_service_disconnected_and_staleness);
    RUN_TEST(test_service_open_space_and_out_of_range_liveness);
    RUN_TEST(test_service_imu_gating_and_body_height_fallback);
    RUN_TEST(test_service_sweep_startup_safety_and_bounce);
    RUN_TEST(test_service_delay_compensated_projection_while_sweeping);
    RUN_TEST(test_service_adc_and_pwm_failure_and_recovery);
    RUN_TEST(test_service_snapshot_nondestructive_take_and_bounded_uart);
    RUN_TEST(test_service_set_servo_angle_bounds_and_pwm_clamping);
    RUN_TEST(test_service_edge_cases_nonmonotonic_early_boot_and_outside_arc_sweep);
    RUN_TEST(test_service_point_decimation_and_liveness);
    RUN_TEST(test_service_point_retention_window_across_poll_gap);
}
