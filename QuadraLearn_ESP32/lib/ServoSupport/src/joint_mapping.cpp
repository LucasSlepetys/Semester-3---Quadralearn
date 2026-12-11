/*
 * Convert physical servo angles to mathematical angles using the CAD HOME.
 * HOME/OTHER determine the physical direction; CAD supplies q_0 and its direction.
 * The reverse conversion and sorted limits are shared with future servo output.
 * These functions never read hardware, clamp feedback or change PWM.
 */
#include "joint_mapping.h"
#include <math.h>
#include <stddef.h>

static const double PI = 3.14159265358979323846;

static int is_direction(int sign) { return sign == 1 || sign == -1; }

int joint_mapping_is_available(const JointMapping *mapping)
{
    return mapping != NULL && mapping->type == JOINT_MAPPING_CAD_LINEAR
        && isfinite(mapping->servo_home_deg) && isfinite(mapping->cad_home_rad)
        && isfinite(mapping->model_home_rad) && is_direction(mapping->servo_away_sign)
        && is_direction(mapping->cad_away_sign) && is_direction(mapping->model_away_sign)
        && isfinite(mapping->servo_to_cad_ratio) && mapping->servo_to_cad_ratio > 0;
}

JointMappingResult joint_mapping_initialize(JointMapping *mapping,
    double servo_home_deg, double servo_other_deg,
    double cad_home_rad, double model_home_rad,
    int cad_away_sign, int model_away_sign, double servo_to_cad_ratio)
{
    if (mapping == NULL) return JOINT_MAPPING_INVALID_INPUT;
    const JointMapping empty = {JOINT_MAPPING_UNCONFIGURED, NAN, NAN, NAN, 0, 0, 0, NAN};
    *mapping = empty;
    if (!isfinite(servo_home_deg) || !isfinite(servo_other_deg)
        || servo_home_deg == servo_other_deg) return JOINT_MAPPING_INVALID_INPUT;

    JointMapping candidate = {
        JOINT_MAPPING_CAD_LINEAR, servo_home_deg, cad_home_rad, model_home_rad,
        servo_other_deg > servo_home_deg ? 1 : -1, //s_a: direction away from HOME.
        cad_away_sign, model_away_sign, servo_to_cad_ratio
    };
    if (!joint_mapping_is_available(&candidate)) return JOINT_MAPPING_INVALID_INPUT;
    *mapping = candidate;
    return JOINT_MAPPING_OK;
}

JointMappingResult joint_angle_from_servo(const JointMapping *mapping,
                                         double servo_angle_deg, double *q_rad)
{
    if (q_rad == NULL || !isfinite(servo_angle_deg)) return JOINT_MAPPING_INVALID_INPUT;
    if (!joint_mapping_is_available(mapping)) return JOINT_MAPPING_UNAVAILABLE;

    double delta = (servo_angle_deg - mapping->servo_home_deg) * (PI / 180.0);
    //c = c_0 + s_c * r * s_a * delta: servo rotation expressed in CAD.
    double c = mapping->cad_home_rad + mapping->cad_away_sign
        * mapping->servo_to_cad_ratio * mapping->servo_away_sign * delta;
    //q = q_0 + (s_q / s_c) * (c - c_0): CAD rotation expressed in our maths.
    double q = mapping->model_home_rad + (double)mapping->model_away_sign
        / mapping->cad_away_sign * (c - mapping->cad_home_rad);
    if (!isfinite(q)) return JOINT_MAPPING_CONVERSION_FAILED;
    *q_rad = q;
    return JOINT_MAPPING_OK;
}

JointMappingResult servo_angle_from_joint(const JointMapping *mapping,
                                         double q_rad, double *servo_angle_deg)
{
    if (servo_angle_deg == NULL || !isfinite(q_rad)) return JOINT_MAPPING_INVALID_INPUT;
    if (!joint_mapping_is_available(mapping)) return JOINT_MAPPING_UNAVAILABLE;

    int sigma = mapping->model_away_sign * mapping->servo_away_sign;
    //a = a_0 + (sigma / r) * (q - q_0) * 180/pi.
    double a = mapping->servo_home_deg + (sigma / mapping->servo_to_cad_ratio)
        * (q_rad - mapping->model_home_rad) * (180.0 / PI);
    if (!isfinite(a)) return JOINT_MAPPING_CONVERSION_FAILED;
    *servo_angle_deg = a;
    return JOINT_MAPPING_OK;
}

JointMappingResult joint_limits_from_servo_limits(const JointMapping *mapping,
    double servo_min_deg, double servo_max_deg, double *q_min_rad, double *q_max_rad)
{
    if (q_min_rad == NULL || q_max_rad == NULL || q_min_rad == q_max_rad
        || !isfinite(servo_min_deg) || !isfinite(servo_max_deg)
        || servo_min_deg >= servo_max_deg) return JOINT_MAPPING_INVALID_INPUT;

    double q1, q2;
    JointMappingResult result = joint_angle_from_servo(mapping, servo_min_deg, &q1);
    if (result != JOINT_MAPPING_OK) return result;
    result = joint_angle_from_servo(mapping, servo_max_deg, &q2);
    if (result != JOINT_MAPPING_OK) return result;
    *q_min_rad = fmin(q1, q2); //A decreasing mapping reverses the endpoints.
    *q_max_rad = fmax(q1, q2);
    return JOINT_MAPPING_OK;
}
