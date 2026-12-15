/*
 * Physical servo pins from Servo Pins.xlsx, Sheet1 rows 8..11.
 * Rows are FL / FR / RL / RR; columns are hip roll / hip pitch / knee pitch.
 * ADC: 12 bits / 12 dB; aim for 10 ms per joint and average the latest 8 samples.
 * PWM pins are stored for the future output service; nothing enables them here.
 */
#include "hardware_settings.h"

const FeedbackSettings ROBOT_FEEDBACK_SETTINGS = {
    {
        // Feedback GPIOs; FR pitch=2 and RR pitch=19 confirmed by the user.
        {4, 5, 6},    // FL.
        {1, 2, 11},   // FR.
        {20, 8, 9},   // RL.
        {17, 19, 12}, // RR.
    },
    12,                             // ADC resolution [bits], using the S3 calibrated single-read driver.
    FEEDBACK_ADC_ATTENUATION_12_DB, // Approx. 0..3.1 V input measurement range.

    // modified during testing: 10000 -> 5000, 8 -> 4  (reduced feedback lag caused during the sample-average window)
    5000, // Desired sample period PER JOINT [us]; verify actual timing on the bench.
    4     // Moving-average count N; smooths voltage over approx. 70 ms at this rate.
};

const int ROBOT_SERVO_PWM_GPIO[LEG_COUNT][JOINT_COUNT] = {
    {7, 15, 16},  // FL.
    {42, 41, 40}, // FR.
    {18, 3, 46},  // RL.
    {45, 48, 47}, // RR.
};

// BNO085 full UART; these settings are shared by the bench and future robot application.
const ImuSettings ROBOT_IMU_SETTINGS = {
    2, 39, 38, -1, // UART number, ESP32 RX, ESP32 TX, reset pin (unconnected).
    3000000,       // Full UART baud rate; PS1 high / PS0 low on the sensor board.
    1024,          // Driver RX buffer [bytes]; inspect backlog/overflow on the bench.
    20000,
    20000,   // Game orientation and calibrated gyro report periods [us].
    300000,  // Boot/reset settling [us]; a clock deadline, never delay().
    1000000, // Maximum time for each setup/report-start stage [us].
    500000,  // Missing-report interval before recovery [us]; not a locomotion age rule.
    1000000, // Interval between failed recovery attempts [us].
    100000,  // Discard an unfinished packet after this RX gap [us].
    1000,    // Host TX byte spacing [us]; protocol requires at least 100 us.
    128,
    2, // Maximum RX bytes and complete packets processed per update call.
    // 3D accel on; in-hand gyro / magnetic / planar off.
    // BNO085 3.2.13 returns 0 for the extra on-table flag; stationary gyro calibration is automatic.
    {1, 0, 0, 0, 0},
    2000000, // Calibration control reply deadline [us]; acquisition still runs.
    5000000  // Explicit Save DCD reply deadline [us]; no automatic save retry.
};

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

    1.65f,                 /* home_v - TODO: replace with bench-calibrated value */
    1500.0f,               /* home_pwm_us */
    1000.0f,               /* us_per_v - TODO: replace with bench-calibrated value */
    1.57f,                 /* rad_per_v - TODO: replace with bench-calibrated value */
    1.5707963267948966f,   /* arc_rad (PI/2) */
    1.5f,                  /* sec_per_sweep */
    0.2617993877991494f,   /* min_arc_rad (PI/12) */
    3.1415926535897932f,   /* max_arc_rad (PI) */
    0.3f,                  /* min_sec_per_sweep */
    10.0f,                 /* max_sec_per_sweep */

    0ULL,      /* delay_us - TODO: replace with bench-calibrated value (max 190000) */
    10000ULL,  /* pot_sample_period_us (100 Hz) */
    20000ULL,  /* sweep_step_period_us (50 Hz) */
    250000ULL, /* max_sensor_age_us (250 ms TF-Luna/IMU liveness) */
    500000ULL, /* max_point_age_us (500 ms buffered obstacle point retention) */
    40000ULL,  /* min_point_interval_us (25 Hz obstacle point decimation) */
    64U        /* max_uart_bytes_per_update */
};
