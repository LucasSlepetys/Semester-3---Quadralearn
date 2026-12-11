/**
 * Separate feedback service: scheduled ADC readings, averaging and snapshots.
 * No PWM, trajectory correction, command-limit clamp or stop decisions.
 * Application calls are serialized; consumers choose their own freshness rules.
 * Diagram: tab 09 FB01-FB26. Robot settings live in Configuration.
 */
#ifndef QUADRALEARN_SERVO_FEEDBACK_H
#define QUADRALEARN_SERVO_FEEDBACK_H

#include "robot_types.h"
#include "servo_configuration.h"

/* Fixed storage capacity, NOT a chosen averaging setting. N is configured below. */
#define FEEDBACK_WINDOW_CAPACITY 64
#define FEEDBACK_GPIO_UNCONFIGURED (-1)

typedef enum {
    FEEDBACK_ADC_ATTENUATION_UNCONFIGURED = 0,
    FEEDBACK_ADC_ATTENUATION_0_DB,
    FEEDBACK_ADC_ATTENUATION_2_5_DB,
    FEEDBACK_ADC_ATTENUATION_6_DB,
    FEEDBACK_ADC_ATTENUATION_12_DB
} FeedbackAdcAttenuation;

/** Acquisition choices, supplied once to initialize(). No robot defaults. */
typedef struct {
    int gpio[LEG_COUNT][JOINT_COUNT]; /**< -1 means no pin assigned. */
    unsigned int adc_resolution_bits; /**< 0 unconfigured; this S3 single-read driver supports 12. */
    FeedbackAdcAttenuation adc_attenuation; /**< Match the verified input voltage range. */
    uint64_t sample_period_us;       /**< Desired interval PER JOINT; 0 unconfigured. */
    unsigned int average_count;     /**< N: 1..FEEDBACK_WINDOW_CAPACITY; 0 unconfigured. */
} FeedbackSettings;

typedef enum {
    FEEDBACK_NOT_INITIALIZED = 0,
    FEEDBACK_READY,                 /**< Setup ready; samples must still warm up. */
    FEEDBACK_PARTIAL,               /**< Usable channels continue; inspect diagnostics. */
    FEEDBACK_INVALID_SETTINGS,      /**< Common settings cannot start acquisition. */
    FEEDBACK_HARDWARE_SETUP_FAILED  /**< No requested channel could be configured. */
} FeedbackInitCode;

/** Machine-readable explanation; this module does not choose a robot response. */
typedef enum {
    FEEDBACK_PROBLEM_NONE = 0,
    FEEDBACK_PROBLEM_NOT_INITIALIZED,
    FEEDBACK_PROBLEM_INVALID_SETTINGS,
    FEEDBACK_PROBLEM_PIN_UNCONFIGURED,
    FEEDBACK_PROBLEM_INVALID_PIN,
    FEEDBACK_PROBLEM_DUPLICATE_PIN,
    FEEDBACK_PROBLEM_ADC_SETUP,
    FEEDBACK_PROBLEM_CALIBRATION_MISSING,
    FEEDBACK_PROBLEM_CALIBRATION_INVALID,
    FEEDBACK_PROBLEM_MAPPING_MISSING,
    FEEDBACK_PROBLEM_WARMING_UP,
    FEEDBACK_PROBLEM_ADC_READ,
    FEEDBACK_PROBLEM_INVALID_SAMPLE,
    FEEDBACK_PROBLEM_OUTSIDE_CALIBRATION,
    FEEDBACK_PROBLEM_MAPPING_CONVERSION
} FeedbackProblem;

/** Latest q [rad], quality and centre-of-window time for each joint.
 * Samples are not simultaneous. A getter copies without acquiring/clearing.
 * Failed readings preserve the last q/time but mark its quality invalid.
 * Diagram: FB15, FB25. Angles: alpha, theta_1, relative theta_2.
 */
typedef struct {
    AngleMeasurement joint[LEG_COUNT][JOINT_COUNT];
} JointFeedbackSnapshot;

/** Diagnostics for one joint; voltage and physical angle have separate quality. */
typedef struct {
    double mean_voltage_V;          /**< Mean of available samples, including warm-up. */
    double min_voltage_V;           /**< Minimum in the same window, not lifetime. */
    double max_voltage_V;           /**< Maximum in the same window; spread=max-min. */
    MeasurementQuality voltage_quality;
    unsigned int samples_collected; /**< 0 after a read failure resets this window. */
    unsigned int samples_required;  /**< Copy of configured N for display. */
    uint64_t oldest_sample_at_us;   /**< Contributing sample times; do not restamp on get. */
    uint64_t newest_sample_at_us;
    double servo_angle_deg;        /**< Physical a; valid only with a full window/table. */
    MeasurementQuality servo_angle_quality;
    uint64_t servo_angle_at_us;    /**< Centre time belonging to this a, even if retained. */
    FeedbackProblem setup_problem; /**< Missing/bad pin, calibration or mapping from init. */
    FeedbackProblem problem;       /**< Latest acquisition/conversion outcome. */
} FeedbackJointDiagnostic;

typedef struct {
    FeedbackInitCode init_code;
    FeedbackJointDiagnostic joint[LEG_COUNT][JOINT_COUNT];
} FeedbackDiagnosticSnapshot;

#ifdef __cplusplus
extern "C" {
#endif

/** Initialize once at startup; references must stay valid and unchanged while running.
 * Pass the application's ServoConfiguration built by servo_configuration_prepare().
 * Configures usable ADC channels without taking samples. Missing tables/mappings
 * do not prevent voltage acquisition. No PWM action, even on failure. FB01/FB26.
 */
FeedbackInitCode servo_feedback_initialize(const FeedbackSettings *settings,
                                           const ServoConfiguration *servo_config);

/** Advance acquisition with current ESP32 microsecond time, NOT dt.
 * At most one ADC conversion per call; no delay() or catch-up sampling loop.
 * ADC conversion itself is synchronous. Call from the application loop. FB02.
 */
void servo_feedback_update(uint64_t now_us);

/** Copy cached q/quality/time to *out; no acquisition or side effects. FB03. */
void servo_feedback_get_snapshot(JointFeedbackSnapshot *out);

/** Reconvert a cached joint after a disabled calibration change; no ADC read or PWM.
 * Raw voltage and sample timestamps are preserved. Incomplete windows stay invalid.
 */
void servo_feedback_refresh_joint(LegId leg, JointId joint);

/** Copy cached diagnostics to *out; no acquisition or side effects. FB04/FB16. */
void servo_feedback_get_diagnostics(FeedbackDiagnosticSnapshot *out);

#ifdef __cplusplus
}
#endif
#endif
