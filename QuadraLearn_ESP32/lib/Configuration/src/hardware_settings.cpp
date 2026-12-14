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
