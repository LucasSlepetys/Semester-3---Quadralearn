/**
 * One owner for installed servo assignments and measured calibration tables.
 * Feedback and future output conversion share this configuration read-only.
 * Startup combines these tables with saved endpoints and CAD references.
 * Diagram: Feedback FB22 and JointMapping tab 12.
 */
#ifndef QUADRALEARN_SERVO_CONFIGURATION_H
#define QUADRALEARN_SERVO_CONFIGURATION_H

#include "robot_types.h"
#include "servo_calibration.h"
#include "joint_mapping.h"

/** Derived command interval, after the configured HOME/OTHER clearances.
 * Read-only for consumers; unavailable limits never mean an unrestricted joint.
 * Feedback does not clamp its measured angle to this interval.
 */
typedef struct {
    int available;
    double servo_min_deg;
    double servo_max_deg;
    double joint_min_rad;
    double joint_max_rad;
} ServoJointLimits;

/** Temporary calibration corrections; zero preserves the supplied table. */
typedef struct {
    double feedback_V; /**< Subtracted from table voltages, never from raw ADC readings. */
    double pwm_us;     /**< Added to the calculated pulse, before output validation. */
} ServoTemporaryOffsets;

typedef struct {
    const char *servo_id;                /**< NULL until the installed ID is verified. */
    ServoCalibration feedback;          /**< Shared a/V/duty table; Feedback ignores duty. NULL means missing. */
    JointMapping mapping;               /**< Derived from endpoints + CAD; rebuilt after an offset change. */
    ServoJointLimits limits;            /**< Separate from mapping availability. */
    ServoTemporaryOffsets temporary_offsets; /**< Currently adjustable only for S14. */
} ServoJointConfiguration;

typedef struct {
    ServoJointConfiguration joint[LEG_COUNT][JOINT_COUNT]; /**< FL/FR/RL/RR; roll/pitch/knee. */
    unsigned int pwm_calibration_frequency_hz; /**< Frequency used for table duties; 0 unknown. */
} ServoConfiguration;

/** Clearance inward from each labelled physical stop, in servo-angle degrees.
 * HOME/OTHER are capture labels, not necessarily the numerical minimum/maximum.
 * Startup applies these margins to the measured endpoints for future commands.
 * They do not clamp feedback readings or establish the endpoints themselves.
 */
typedef struct {
    double home_deg;  /**< Distance inward from captured HOME. */
    double other_deg; /**< Distance inward from captured OTHER. */
} ServoJointClearance;

#ifdef __cplusplus
extern "C" {
#endif
extern const ServoConfiguration ROBOT_SERVO_CONFIGURATION;
extern const double TEMP_OFFSET_FEEDBACK_V;
extern const double TEMP_OFFSET_PWM_US;

/** Use the original table with its temporary voltage correction; raw V is unchanged. */
int servo_configuration_angle_from_feedback(const ServoJointConfiguration *servo,
                                            double voltage_V, double *angle_deg);

/** Add the temporary pulse correction; reject pulses outside the original table range. */
int servo_configuration_pulse_from_angle(const ServoJointConfiguration *servo,
    double angle_deg, unsigned int frequency_hz, double *pulse_us);

/** Update only S14 and rebuild its HOME/OTHER mapping and cleared limits.
 * Returns NULL on success, otherwise a reason code and leaves *out unchanged.
 * Caller must keep S14 disabled, with no pending output transition, then refresh
 * its cached Feedback conversion. This function never reads ADC or writes PWM.
 */
const char *servo_configuration_set_s14_offsets(ServoConfiguration *out,
                                               double feedback_V, double pwm_us);
extern const ServoJointClearance ROBOT_JOINT_CLEARANCES[LEG_COUNT][JOINT_COUNT];

/** Build the application's installed configuration once at startup (no hardware).
 * Uses ROBOT_SERVO_CONFIGURATION, ROBOT_INSTALLED_ENDPOINTS, ROBOT_GEOMETRY and
 * ROBOT_JOINT_CLEARANCES. Returns the number of available mappings; NULL returns 0.
 * Missing/mismatched data leave that mapping unavailable; V/a can still be read.
 * Bad clearances leave only command limits unavailable. Keep *out alive and
 * unchanged except for the explicit disabled S14 adjustment above.
 * Rerun at next startup after editing the captured raw endpoint voltages.
 */
unsigned int servo_configuration_prepare(ServoConfiguration *out);
#ifdef __cplusplus
}
#endif
#endif
