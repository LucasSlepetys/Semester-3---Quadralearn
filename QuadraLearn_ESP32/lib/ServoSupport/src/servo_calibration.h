/** Shared calibration record and voltage-to-angle maths; no hardware or robot values. */
#ifndef QUADRALEARN_SERVO_CALIBRATION_H
#define QUADRALEARN_SERVO_CALIBRATION_H

typedef struct {
    double servo_angle_deg; /**< Physical servo angle a, not mathematical q. */
    double feedback_V;      /**< Voltage measured at the ADC signal input. */
    double pwm_duty_percent; /**< Measured duty at the table frequency; NAN if absent. Unused by Feedback. */
} ServoCalibrationPoint;

typedef struct {
    const ServoCalibrationPoint *points; /**< Borrowed table; NULL means missing. */
    unsigned int point_count;            /**< Number of rows, not intervals. */
} ServoCalibration;

#ifdef __cplusplus
extern "C" {
#endif

/** Angles must increase; voltages must strictly increase or strictly decrease. */
int servo_calibration_is_valid(const ServoCalibration *calibration);

/** Interpolate V -> a. Return 1 on success; otherwise leave *servo_angle_deg unchanged.
 * No extrapolation, joint-limit clamp or PWM calibration is used here. */
int servo_angle_from_feedback(const ServoCalibration *calibration,
                             double feedback_V, double *servo_angle_deg);

/** Check the angle/duty curve independently of feedback voltages. */
int servo_pwm_calibration_is_valid(const ServoCalibration *calibration);

/** Interpolate a -> duty -> pulse [us] at the measured table frequency.
 * No extrapolation. Return 0 without changing *pulse_us on failure. */
int servo_pulse_from_angle(const ServoCalibration *calibration, double servo_angle_deg,
                           unsigned int frequency_hz, double *pulse_us);

#ifdef __cplusplus
}
#endif
#endif
