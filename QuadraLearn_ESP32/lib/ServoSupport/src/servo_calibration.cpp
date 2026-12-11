/*
 * Shared calibration maths: voltage V -> physical angle a; a -> calibrated PWM.
 * It uses the two surrounding calibration rows; no robot values live here.
 * Feedback can use this before installed CAD/joint mapping is available.
 */
#include "servo_calibration.h"
#include <math.h>
#include <stddef.h>

int servo_calibration_is_valid(const ServoCalibration *calibration)
{
    if (calibration == NULL || calibration->points == NULL || calibration->point_count < 2) return 0;
    const ServoCalibrationPoint *p = calibration->points;
    int increases = p[1].feedback_V > p[0].feedback_V;
    for (unsigned int i = 0; i < calibration->point_count; i++) {
        if (!isfinite(p[i].servo_angle_deg) || !isfinite(p[i].feedback_V) || p[i].feedback_V < 0) return 0;
        if (i == 0) continue;
        if (p[i].servo_angle_deg <= p[i - 1].servo_angle_deg) return 0;
        if (increases ? p[i].feedback_V <= p[i - 1].feedback_V : p[i].feedback_V >= p[i - 1].feedback_V) return 0;
    }
    return 1;
}

int servo_angle_from_feedback(const ServoCalibration *calibration,
                             double feedback_V, double *servo_angle_deg)
{
    if (servo_angle_deg == NULL || !isfinite(feedback_V) || !servo_calibration_is_valid(calibration)) return 0;
    const ServoCalibrationPoint *p = calibration->points;
    for (unsigned int i = 0; i + 1 < calibration->point_count; i++) {
        double V0 = p[i].feedback_V;
        double V1 = p[i + 1].feedback_V;
        if (feedback_V < fmin(V0, V1) || feedback_V > fmax(V0, V1)) continue;
        //a = a0 + (V - V0)/(V1 - V0) * (a1 - a0).
        double a = p[i].servo_angle_deg + (feedback_V - V0) / (V1 - V0)
                   * (p[i + 1].servo_angle_deg - p[i].servo_angle_deg);
        if (!isfinite(a)) return 0;
        *servo_angle_deg = a;
        return 1;
    }
    return 0;
}

//Validate only output data; bad/missing duties must not break feedback reading.
int servo_pwm_calibration_is_valid(const ServoCalibration *calibration)
{
    if (!calibration || !calibration->points || calibration->point_count < 2) return 0;
    const ServoCalibrationPoint *p = calibration->points;
    int increases = p[1].pwm_duty_percent > p[0].pwm_duty_percent;
    for (unsigned int i = 0; i < calibration->point_count; i++) {
        if (!isfinite(p[i].servo_angle_deg) || !isfinite(p[i].pwm_duty_percent)
            || p[i].pwm_duty_percent <= 0 || p[i].pwm_duty_percent >= 100) return 0;
        if (!i) continue;
        if (p[i].servo_angle_deg <= p[i-1].servo_angle_deg) return 0;
        if (increases ? p[i].pwm_duty_percent <= p[i-1].pwm_duty_percent
                      : p[i].pwm_duty_percent >= p[i-1].pwm_duty_percent) return 0;
    }
    return 1;
}

int servo_pulse_from_angle(const ServoCalibration *calibration, double a,
                           unsigned int frequency_hz, double *pulse_us)
{
    if (!pulse_us || !frequency_hz || !isfinite(a) || !servo_pwm_calibration_is_valid(calibration)) return 0;
    const ServoCalibrationPoint *p = calibration->points;
    for (unsigned int i = 0; i+1 < calibration->point_count; i++) {
        if (a < p[i].servo_angle_deg || a > p[i+1].servo_angle_deg) continue;
        //D = D0 + (a-a0)/(a1-a0) * (D1-D0); pulse = D/100 * period.
        double D = p[i].pwm_duty_percent + (a-p[i].servo_angle_deg)
            / (p[i+1].servo_angle_deg-p[i].servo_angle_deg)
            * (p[i+1].pwm_duty_percent-p[i].pwm_duty_percent);
        double pulse = D / 100.0 * (1000000.0 / frequency_hz);
        if (!isfinite(pulse) || pulse < 1 || pulse >= 1000000.0 / frequency_hz) return 0;
        *pulse_us = pulse;
        return 1;
    }
    return 0;
}
