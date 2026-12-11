/**
 * Shared BNO085 measurements: cooperative UART acquisition and robot-frame snapshots.
 * Initialize once, update frequently, then copy snapshots from any consumer.
 * Explicit calibration requests are asynchronous; no PWM, balance correction or tare.
 * Diagram: tab 15. Calls are serialized in the application loop, like Feedback.
 */
#ifndef QUADRALEARN_IMU_H
#define QUADRALEARN_IMU_H
#include "robot_types.h"
#include "robot_geometry.h"

/** Dynamic calibration processes inside the BNO085; not robot-axis mounting offsets. */
typedef struct {
    int accelerometer, gyroscope, magnetometer;
    int planar_accelerometer;
    int on_table_gyroscope; /**< Extra SH-2 flag; use 0 for this BNO085, not a gyro ON/OFF control. */
} ImuCalibrationConfig;

/** Connection and acquisition choices; the robot values live in Configuration. */
typedef struct {
    int uart_port, rx_gpio, tx_gpio, reset_gpio; /**< reset_gpio must remain -1 in this driver. */
    uint32_t baud_rate;
    unsigned int rx_buffer_bytes;
    uint32_t orientation_period_us, gyro_period_us;
    uint32_t boot_wait_us, response_timeout_us, missing_report_us, retry_period_us;
    uint32_t partial_packet_timeout_us, tx_byte_spacing_us;
    unsigned int rx_bytes_per_update, packets_per_update;
    ImuCalibrationConfig calibration; /**< Applied again after each sensor reset. */
    uint32_t calibration_timeout_us, save_timeout_us;
} ImuSettings;

typedef enum {
    IMU_NOT_INITIALIZED, IMU_BOOT_WAIT, IMU_RESET_SENDING, IMU_RESET_WAIT,
    IMU_IDENTIFYING, IMU_CONFIGURING_CALIBRATION, IMU_CONFIGURING_GAME, IMU_CONFIGURING_GYRO,
    IMU_WAITING_REPORTS, IMU_STREAMING, IMU_RETRY_WAIT, IMU_SETUP_ERROR
} ImuState;

typedef enum {
    IMU_PROBLEM_NONE, IMU_PROBLEM_SETTINGS, IMU_PROBLEM_UART_SETUP,
    IMU_PROBLEM_PACKET, IMU_PROBLEM_PACKET_TIMEOUT, IMU_PROBLEM_RX_OVERFLOW,
    IMU_PROBLEM_RESPONSE_TIMEOUT, IMU_PROBLEM_MISSING_REPORT,
    IMU_PROBLEM_SENSOR_RESET, IMU_PROBLEM_QUATERNION, IMU_PROBLEM_TIMESTAMP,
    IMU_PROBLEM_SEQUENCE, IMU_PROBLEM_UNSUPPORTED_REPORT, IMU_PROBLEM_CALIBRATION
} ImuProblem;

typedef enum {
    IMU_CAL_NONE, IMU_CAL_CONFIGURE, IMU_CAL_READ, IMU_CAL_SAVE
} ImuCalibrationAction;
typedef enum {
    IMU_CAL_IDLE, IMU_CAL_PENDING, IMU_CAL_SUCCEEDED, IMU_CAL_SENSOR_ERROR,
    IMU_CAL_SETTINGS_MISMATCH, IMU_CAL_TIMED_OUT, IMU_CAL_INTERRUPTED
} ImuCalibrationResult;
typedef enum {
    IMU_REQUEST_QUEUED, IMU_REQUEST_BUSY, IMU_REQUEST_NOT_READY, IMU_REQUEST_INVALID_CONFIG
} ImuCalibrationRequestResult;

/** Latest operation and known sensor settings. SUCCEEDED means an acknowledged command,
 * not physically verified calibration. SAVE success confirms DCD storage in sensor flash.
 * operation_id identifies an operation within this ESP32 session; only one may be pending.
 */
typedef struct {
    ImuCalibrationAction action;
    ImuCalibrationResult result;
    uint32_t operation_id, reference_epoch;
    uint64_t started_at_us, completed_at_us;
    int sensor_status;              /**< -1 until a matching sensor reply arrives. */
    int settings_known;
    ImuCalibrationConfig settings;
} ImuCalibrationSnapshot;

typedef struct {
    double xyz_rad_s[3];            /**< Body-axis omega; not generally Euler-angle derivatives. */
    MeasurementQuality quality;
    uint64_t sampled_at_us;
} AngularVelocityMeasurement;

/** Latest body measurements. A valid conversion does not imply high sensor accuracy.
 * Yaw uses the sensor's drifting Game reference, not magnetic north; no automatic zero.
 * reference_epoch changes after reset/recovery; never assume yaw is continuous across it.
 * sampled_at_us is estimated in the ESP32 clock from UART observation + SH-2 timing.
 * UART buffering/service latency is not removed; inspect diagnostic gaps/backlog too.
 */
typedef struct {
    AngleMeasurement roll, pitch, yaw;
    AngularVelocityMeasurement gyro;
    unsigned int orientation_accuracy, gyro_accuracy;
    uint32_t reference_epoch;
} ImuSnapshot;

/** Timing/quality for one independent stream; getters never refresh these times. */
typedef struct {
    MeasurementQuality quality;
    unsigned int accuracy;          /**< Sensor status 0..3, not an angle bound. */
    uint64_t sampled_at_us, received_at_us;
    int64_t report_offset_us;       /**< SH-2 offset relative to host-observed packet start. */
    uint64_t last_gap_us, max_gap_us;
    uint32_t count;
} ImuStreamDiagnostic;

/** Acquisition facts, not a decision about whether the robot may walk. */
typedef struct {
    ImuState state;
    ImuProblem problem;             /**< Current setup/recovery problem; NONE during streaming. */
    ImuProblem last_problem;        /**< Retained until initialize; transient problems remain inspectable. */
    uint32_t problem_count, reset_count, recovery_count, reference_epoch;
    int mounting_verified;
    double quaternion_WI[4];        /**< Sensor orientation: w, x, y, z. */
    double sensor_rpy_rad[3], sensor_gyro_rad_s[3]; /**< Displayable before R_BI is confirmed. */
    ImuStreamDiagnostic orientation, gyro;
    uint32_t packets, malformed_packets, packet_timeouts, sequence_gaps, duplicate_packets;
    uint32_t uart_errors, rx_bytes, tx_bytes, unsupported_reports;
    unsigned int rx_pending_bytes, max_rx_pending_bytes;
    uint64_t last_update_us, max_update_us, max_service_gap_us;
    uint32_t device_part_number, orientation_interval_us, gyro_interval_us;
} ImuDiagnosticSnapshot;

#ifdef __cplusplus
extern "C" {
#endif
/** Copy settings/mounting and open UART without waiting for the sensor.
 * Return 1 when setup can proceed, 0 for configuration/UART failure; not measurement readiness.
 * Unknown mounting still permits sensor-frame acquisition for the bench.
 */
int imu_initialize(const ImuSettings *settings, const ImuMountGeometry *mounting);
/** Advance bounded acquisition/setup/recovery using current ESP32 time, not dt. No waiting. */
void imu_update(uint64_t now_us);
/** Copy latest robot-frame values, quality and original times; no new acquisition. */
void imu_get_snapshot(ImuSnapshot *out);
/** Copy acquisition diagnostics and sensor-frame readings; no clearing or new acquisition. */
void imu_get_diagnostics(ImuDiagnosticSnapshot *out);
/** Queue dynamic calibration settings while streaming; no waiting or flash write.
 * operation_id receives the accepted operation number (may be NULL).
 */
ImuCalibrationRequestResult imu_configure_calibration(const ImuCalibrationConfig *config, uint32_t *operation_id);
/** Queue a read of the sensor's enabled calibration processes; no flash write. */
ImuCalibrationRequestResult imu_read_calibration(uint32_t *operation_id);
/** Explicitly queue Save DCD Now after the caller's physical review; never retried automatically.
 * QUEUED is not saved. Check matching operation_id + SUCCEEDED before removing sensor power.
 */
ImuCalibrationRequestResult imu_save_calibration(uint32_t *operation_id);
/** Copy the last command result and settings; this does not acquire or save anything. */
void imu_get_calibration_snapshot(ImuCalibrationSnapshot *out);
#ifdef __cplusplus
}
#endif
#endif
