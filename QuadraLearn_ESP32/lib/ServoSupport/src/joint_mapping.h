/** Shared servo a <-> CAD reference <-> mathematical q conversion (diagram tab 12).
 * Pure angle calculations: no ADC, PWM, clamping or robot stop decisions.
 */
#ifndef QUADRALEARN_JOINT_MAPPING_H
#define QUADRALEARN_JOINT_MAPPING_H

typedef enum {
    JOINT_MAPPING_UNCONFIGURED = 0,
    JOINT_MAPPING_CAD_LINEAR
} JointMappingType;

typedef struct {
    JointMappingType type;
    double servo_home_deg;     /**< a_0, obtained from the captured HOME voltage. */
    double cad_home_rad;       /**< c_0, Fusion joint angle at HOME. */
    double model_home_rad;     /**< q_0, mathematical angle at the same HOME. */
    int servo_away_sign;       /**< s_a = sign(a_OTHER - a_0). */
    int cad_away_sign;         /**< s_c, CAD direction away from HOME (+1/-1). */
    int model_away_sign;       /**< s_q, mathematical direction away from HOME. */
    double servo_to_cad_ratio; /**< r > 0: CAD rotation / servo shaft rotation. */
} JointMapping;

typedef enum {
    JOINT_MAPPING_OK,
    JOINT_MAPPING_UNAVAILABLE,
    JOINT_MAPPING_INVALID_INPUT,
    JOINT_MAPPING_CONVERSION_FAILED
} JointMappingResult;

#ifdef __cplusplus
extern "C" {
#endif
/** Build one mapping from converted endpoints and verified CAD references.
 * Angles a are degrees; c and q are radians. Both signs must be +1 or -1.
 * Failure leaves *mapping unconfigured; equal endpoints cannot define s_a.
 */
JointMappingResult joint_mapping_initialize(JointMapping *mapping,
    double servo_home_deg, double servo_other_deg,
    double cad_home_rad, double model_home_rad,
    int cad_away_sign, int model_away_sign, double servo_to_cad_ratio);

/** Return 1 only when all parameters define the agreed linear mapping. */
int joint_mapping_is_available(const JointMapping *mapping);

/** a [deg] -> q [rad]; no installed-limit clamp. Output unchanged on failure. */
JointMappingResult joint_angle_from_servo(const JointMapping *mapping,
                                         double servo_angle_deg, double *q_rad);

/** q [rad] -> a [deg]; future output callers must separately check command limits.
 * This calculates an angle only. Output unchanged on failure; no PWM is sent.
 */
JointMappingResult servo_angle_from_joint(const JointMapping *mapping,
                                         double q_rad, double *servo_angle_deg);

/** Convert an already-cleared servo interval to sorted mathematical limits.
 * a_min < a_max, in degrees. Both q outputs stay unchanged on failure.
 */
JointMappingResult joint_limits_from_servo_limits(const JointMapping *mapping,
    double servo_min_deg, double servo_max_deg, double *q_min_rad, double *q_max_rad);
#ifdef __cplusplus
}
#endif
#endif
