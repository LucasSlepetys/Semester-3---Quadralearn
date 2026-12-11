/*
 * Standing target maths; no UART, feedback reads or PWM writes.
 * All foot bottoms share the planned ground plane, then shared transforms/IK find q.
 * A common quintic ramp moves all twelve joints from their own measured angles.
 * This is an airborne joint path, not a grounded fixed-contact posture change.
 */
#include "standing_posture.h"
#include "coordinate_transform.h"
#include "inverse_kinematics.h"
#include <math.h>

static RequestResult result(LocoCode code, int leg=-1, int joint=-1)
{
    RequestResult r = {};
    r.accepted = code==LOCO_OK; r.code = code;
    r.leg = (LegId)leg; r.joint = (JointId)joint;
    return r;
}

//Check the entire batch, including calibrated pulse conversion, without output.
RequestResult standing_check_targets(const LocomotionConfig *config, const JointAngles *targets)
{
    if (!config || !config->servos || !targets) return result(LOCO_INVALID_CONFIGURATION);
    for (int l=0; l<LEG_COUNT; l++) for (int j=0; j<JOINT_COUNT; j++) {
        const ServoJointConfiguration *c = &config->servos->joint[l][j];
        const ServoJointLimits *limits = &c->limits;
        double q = targets->q_rad[l][j], a, pulse;
        if (!isfinite(q)) return result(LOCO_INVALID_ARGUMENT,l,j);
        if (!limits->available || !isfinite(limits->joint_min_rad) || !isfinite(limits->joint_max_rad)
            || limits->joint_min_rad>limits->joint_max_rad) return result(LOCO_INVALID_CONFIGURATION,l,j);
        if (q<limits->joint_min_rad || q>limits->joint_max_rad) {
            RequestResult r = result(LOCO_JOINT_LIMIT,l,j);
            r.has_angle_details = true; r.angle_rad = q;
            r.minimum_rad = limits->joint_min_rad; r.maximum_rad = limits->joint_max_rad;
            return r;
        }
        if (servo_angle_from_joint(&c->mapping,q,&a)!=JOINT_MAPPING_OK
            || !servo_configuration_pulse_from_angle(c,a,config->servos->pwm_calibration_frequency_hz,&pulse)
            || pulse<1.0 || pulse>=20000.0) return result(LOCO_INVALID_CONFIGURATION,l,j);
    }
    return result(LOCO_OK);
}

//Calculate ball centres from the chosen foot bottoms, then solve each leg in B.
RequestResult standing_calculate_targets(const LocomotionConfig *config,
                                         const PostureCommand *posture, JointAngles *out)
{
    if (!config) return result(LOCO_INVALID_ARGUMENT);
    double p_W[LEG_COUNT][3] = {};
    for (int l=0; l<LEG_COUNT; l++) for (int k=0; k<2; k++) p_W[l][k] = config->nominal_foot_xy_m[l][k];
    return standing_calculate_targets_at_feet(config,posture,p_W,out);
}

//Shared planted-foot calculation; callers own the fixed ground-frame foot bottoms.
RequestResult standing_calculate_targets_at_feet(const LocomotionConfig *config,
    const PostureCommand *posture, const double foot_bottom_W_m[LEG_COUNT][3], JointAngles *out)
{
    const double xy[2]={0,0};
    return standing_calculate_targets_at_pose(config,posture,xy,0,foot_bottom_W_m,out);
}

RequestResult standing_calculate_targets_at_pose(const LocomotionConfig *config,
    const PostureCommand *posture, const double body_xy_W_m[2], double heading_rad,
    const double foot_bottom_W_m[LEG_COUNT][3], JointAngles *out)
{
    if (!config || !config->geometry || !posture || !foot_bottom_W_m || !body_xy_W_m || !out) return result(LOCO_INVALID_ARGUMENT);
    if (!isfinite(body_xy_W_m[0]) || !isfinite(body_xy_W_m[1]) || !isfinite(heading_rad)) return result(LOCO_INVALID_ARGUMENT);
    if (!isfinite(posture->height_m) || posture->height_m<=0
        || !isfinite(posture->roll_rad) || !isfinite(posture->pitch_rad)) return result(LOCO_INVALID_ARGUMENT);
    const double h = posture->height_m, phi = posture->roll_rad, theta = posture->pitch_rad;
    double b_W[3] = {body_xy_W_m[0],body_xy_W_m[1],h}, R_WB[3][3];
    double psi=heading_rad;
    if (body_rotation_matrix(psi,theta,phi,R_WB)!=KINEMATICS_OK) return result(LOCO_INVALID_ARGUMENT);
    JointAngles q_g = {};
    for (int l=0; l<LEG_COUNT; l++) {
        const LegGeometry *g = &config->geometry->leg[l];
        const double *p_W = foot_bottom_W_m[l];
        double c_W[3], c_B[3];
        double r_b = g->ball_radius_m;
        if (foot_bottom_to_center_world(p_W,r_b,c_W)!=KINEMATICS_OK
            || point_world_to_body(c_W,b_W,R_WB,c_B)!=KINEMATICS_OK) return result(LOCO_INVALID_CONFIGURATION,l);
        KinematicsResult k = leg_inverse_kinematics(g,c_B,q_g.q_rad[l]);
        if (k!=KINEMATICS_OK) return result(LOCO_UNREACHABLE_TARGET,l);
    }
    RequestResult r = standing_check_targets(config,&q_g);
    if (r.accepted) *out = q_g;
    return r;
}

//The peak derivative of the quintic blend is 1.875; use it to bound joint speed.
void standing_begin(const LocomotionConfig *config, const JointAngles *start,
                    const JointAngles *destination, uint64_t now_us, StandingTransition *out)
{
    double d = 0;
    for (int l=0; l<LEG_COUNT; l++) for (int j=0; j<JOINT_COUNT; j++) {
        double q_s = start->q_rad[l][j], q_g = destination->q_rad[l][j];
        d = fmax(d,fabs(q_g-q_s));
    }
    double v_q = config->max_joint_speed_rad_s;
    double T_min = config->preparation_min_duration_s;
    double T = fmax(T_min,1.875*d/v_q);
    out->start = *start; out->destination = *destination;
    out->duration_s = T; out->started_at_us = now_us;
}

//Sample once using elapsed ESP32 time; the coordinator handles missed deadlines.
int standing_update(const StandingTransition *transition, uint64_t now_us, JointAngles *out)
{
    double t = (double)(now_us-transition->started_at_us)*1e-6;
    double T = transition->duration_s;
    double u = fmin(1.0,fmax(0.0,t/T));
    double s = u*u*u*(10.0+u*(-15.0+6.0*u));
    for (int l=0; l<LEG_COUNT; l++) for (int j=0; j<JOINT_COUNT; j++) {
        double q_s = transition->start.q_rad[l][j], q_g = transition->destination.q_rad[l][j];
        out->q_rad[l][j] = u>=1.0 ? q_g : q_s+s*(q_g-q_s);
    }
    return u>=1.0;
}
