/*
 * One editable place for supported preparation and grounded posture settings.
 * The footprint uses each measured hip origin; no CAD dimensions are copied.
 * Walking, nominal return and support trials use the same motion settings.
 */
#include "locomotion_settings.h"
#include <string.h>

//Foot x/y displacement from its own hip roll [m]: FL, FR, RL, RR.
static const double FOOT_OFFSET_M[LEG_COUNT][2] = {
    {-0.035, 0.020}, {-0.035, -0.020},
    {-0.035, 0.020}, {-0.035, -0.020}
};
//Initial chassis-origin height [m]; 0.150 allows longer steps than 0.160.
static const double INITIAL_BODY_HEIGHT_M = 0.150;
//Initial body attitude [degrees]; PC requests may replace this before preparation.
static const double INITIAL_ROLL_DEG = 0.0, INITIAL_PITCH_DEG = 0.0;
//Shared commanded joint cap = min(base * motion multiplier, ceiling) [degrees/s].
//This is a command limit, not a measured motor capability.
static const double BASE_JOINT_SPEED_DEG_S = 40.0, MAX_JOINT_SPEED_DEG_S = 240.0;
//Even a short movement takes at least this long [s].
static const double PREPARATION_MIN_DURATION_S = 3.0;
//Maximum grounded height-change speed [m/s].
static const double POSTURE_HEIGHT_SPEED_M_S = 0.015;
//Maximum grounded roll/pitch speed [degrees/s].
static const double POSTURE_ANGLE_SPEED_DEG_S = 10.0;
//Minimum nonzero grounded posture transition [s]; rate limits can extend it.
static const double POSTURE_MIN_DURATION_S = 1.0;
//Initial feedback may be at most this old; later feedback is warning-only.
static const uint64_t INITIAL_FEEDBACK_MAX_AGE_US = 250000;
//New targets at most every 20 ms; a longer-than-100-ms control gap interrupts preparation.
static const uint64_t CONTROL_PERIOD_US = 20000, MAX_UPDATE_GAP_US = 100000;

// TROT ONLY. Starting values for a supported test on flat ground.
// Swing one diagonal, then plant all four before exchanging pairs.
// Full period = 2 * (swing + overlap) * CONTROL_PERIOD_US = 600 ms.
// Lower lift reduces knee speed. Trim moves the landing footprint, +x forward, +y left.
// The zero-gain IMU remains a monitor. Do not increase limits to force a fast run.
static const double TROT_RAD_PER_DEG = 3.14159265358979323846 / 180.0;
static const TrotSettings TROT = {
    12, 3,                 // swing, overlap [frames]. Keep at least 3 overlap frames.
    0.007, 0.120,          // lift [m], full straight speed [m/s]
    0.600,                 // full pivot [rad/s]. 0.36 rad per 600 ms cycle.
    0.100, 0.55,           // forward [m/s^2] and yaw [rad/s^2] acceleration
    205.0 * TROT_RAD_PER_DEG,    // commanded joint speed, also capped by shared 240 deg/s
    0.0035, 0.000,         // footprint trim [m]. CAD CoM is ~3.7 mm ahead of foot centre
    3.0 * TROT_RAD_PER_DEG,      // reserve inside each installed limit
    0.015,                 // maximum projected CoM offset from diagonal [m], heuristic
    12.0 * TROT_RAD_PER_DEG,     // abort above this roll/pitch error [rad]
    24.0 * TROT_RAD_PER_DEG,     // persistent feedback error threshold [rad]
    300000, 450000000,      // feedback timeout, maximum continuous trot [us]
    25                     // initial teleop percentage. Full speed is explicit.
};

//Grounded correction only; false keeps the planned posture open-loop.
static const bool ATTITUDE_ENABLED = true;
//P: extra tilt per measured angle error; order is roll, pitch.
static const double ATTITUDE_KP[2] = {0, 0};
//D [s]: damp angular motion relative to the moving reference.
static const double ATTITUDE_KD_S[2] = {0.0, 0.0};
//I [1/s]: persistent-error correction; zero also disables accumulation.
static const double ATTITUDE_KI_PER_S[2] = {0, 0};
//Maximum extra tilt [degrees]; reaching this bound reports LIMITED.
static const double ATTITUDE_MAX_CORRECTION_DEG[2] = {8.0, 8.0};
//Maximum change in extra tilt [degrees/s]; the combined joint cap still applies.
static const double ATTITUDE_MAX_RATE_DEG_S[2] = {10.0, 10.0};
//Maximum I contribution [degrees]; accumulation is disabled when Ki is zero.
static const double ATTITUDE_MAX_INTEGRAL_DEG[2] = {8.0, 8.0};
//Older roll, pitch or gyro pauses the whole adjustment; Apply explicitly recovers.
static const uint64_t ATTITUDE_MAX_IMU_AGE_US = 150000;

//Requested predicted support margin [m]; an additional CoM allowance is added below.
static const double SUPPORT_MARGIN_M = 0.025;
//Extra body translation [m], relative to the automatic target: FL, FR, RL, RR.
static const double SUPPORT_TRIM_FORWARD_M[LEG_COUNT] = {0,0,0,0};
//Positive is left, for every leg [m]; negative is right.
static const double SUPPORT_TRIM_LEFT_M[LEG_COUNT] = {0,0,0,0};
//Maximum distance from the standing body origin [m], including the trim.
static const double SUPPORT_MAXIMUM_SHIFT_M = 0.080;
//Baseline body shift speed [m/s], multiplied by MOTION_SPEED_MULTIPLIER.
static const double SUPPORT_SHIFT_SPEED_M_S = 0.045;
//Shared foot-bottom clearance [m]. Step distance is only for the single-leg trial.
//Walking displacement instead comes from requested velocity * cycle_s.
static const double SUPPORT_SWING_LIFT_M = 0.020, SUPPORT_STEP_FORWARD_M = 0.020;
//Baseline lift/step/lower speed [m/s], multiplied by MOTION_SPEED_MULTIPLIER.
static const double SUPPORT_FOOT_SPEED_M_S = 0.060;
//Extra inset [m] for imperfect CoM knowledge; this is not a measured error bound.
static const double SUPPORT_COM_ALLOWANCE_M = 0.002;
//Preview extra roll/pitch [degrees] around the current correction; runtime checks remain active.
static const double SUPPORT_CORRECTION_RESERVE_DEG = 1.0;

//Shared motion multiplier: speeds increase; segment times decrease. Loaded speed is not guaranteed.
//Applies to walking, return and support trials. PID and posture speeds stay independent.
static const double MOTION_SPEED_MULTIPLIER = 8.0;
//Shared baseline segment minimum and pause after shift [s], divided by the multiplier.
static const double SUPPORT_MINIMUM_MOTION_S = 0.5, SUPPORT_SHIFT_HOLD_S = 0.25;
//Baseline four-leg cycle [s], divided by the multiplier below; caps can extend it.
static const double CRAWL_CYCLE_S = 24.0;
//Baseline PC motion [m/s, rad/s], multiplied below to keep the same travel per cycle.
static const double CRAWL_FORWARD_M_S = 0.0014, CRAWL_YAW_RAD_S = 0.0;
//Maximum requested translation [m] and heading change [degrees] per cycle.
//50 mm passed at 150 mm height; at 160 mm use the 36 mm default travel first.
static const double CRAWL_MAX_STRIDE_M = 0.050, CRAWL_MAX_CYCLE_YAW_DEG = 12.0;
//Baseline motion ramps; multiplied by speed squared to preserve the same path.
static const double CRAWL_VELOCITY_RAMP_M_S2 = 0.0005, CRAWL_YAW_RAMP_RAD_S2 = 0.005;
//Baseline heading speed with all four feet down [degrees/s]; multiplied below.
static const double CRAWL_BODY_YAW_SPEED_DEG_S = 5.0;
//A foot closer than this [m] needs no nominal-return step.
static const double CRAWL_NOMINAL_TOLERANCE_M = 0.001;
//Lookahead resolution per segment; every sample and tilt variant is checked.
static const unsigned CRAWL_LOOKAHEAD_INTERVALS = 4;
//Preview work budget per update; all the same points are still checked.
static const unsigned CRAWL_LOOKAHEAD_POINTS_PER_UPDATE = 4;

void locomotion_settings_prepare(LocomotionConfig *out, const ServoConfiguration *servos)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->geometry = &ROBOT_GEOMETRY;
    out->servos = servos;
    for (int l=0; l<LEG_COUNT; l++) for (int k=0; k<2; k++) {
        double h = ROBOT_GEOMETRY.leg[l].hip_position_B_m[k];
        double d = FOOT_OFFSET_M[l][k];
        out->nominal_foot_xy_m[l][k] = h + d;
    }
    const double r = 3.14159265358979323846 / 180.0;
    out->initial_posture = {INITIAL_BODY_HEIGHT_M, INITIAL_ROLL_DEG*r, INITIAL_PITCH_DEG*r};
    out->initial_feedback_max_age_us = INITIAL_FEEDBACK_MAX_AGE_US;
    out->control_period_us = CONTROL_PERIOD_US;
    out->max_update_gap_us = MAX_UPDATE_GAP_US;
    out->preparation_min_duration_s = PREPARATION_MIN_DURATION_S;
    out->posture_height_speed_m_s = POSTURE_HEIGHT_SPEED_M_S;
    out->posture_angle_speed_rad_s = POSTURE_ANGLE_SPEED_DEG_S*r;
    out->posture_min_duration_s = POSTURE_MIN_DURATION_S;
    double k=MOTION_SPEED_MULTIPLIER;
    double v_q=BASE_JOINT_SPEED_DEG_S*k;
    if(v_q>MAX_JOINT_SPEED_DEG_S) v_q=MAX_JOINT_SPEED_DEG_S;
    out->max_joint_speed_rad_s=v_q*r;
    out->trot = TROT;
    out->crawl = {CRAWL_CYCLE_S/k, CRAWL_FORWARD_M_S*k, CRAWL_YAW_RAD_S*k,
        CRAWL_MAX_STRIDE_M, CRAWL_MAX_CYCLE_YAW_DEG*r,
        CRAWL_VELOCITY_RAMP_M_S2*k*k, CRAWL_YAW_RAMP_RAD_S2*k*k,
        CRAWL_BODY_YAW_SPEED_DEG_S*r*k,
        CRAWL_NOMINAL_TOLERANCE_M, CRAWL_LOOKAHEAD_INTERVALS,
        CRAWL_LOOKAHEAD_POINTS_PER_UPDATE};
    out->attitude.enabled = ATTITUDE_ENABLED;
    out->attitude.max_imu_age_us = ATTITUDE_MAX_IMU_AGE_US;
    out->support.margin_m = SUPPORT_MARGIN_M;
    out->support.maximum_shift_m = SUPPORT_MAXIMUM_SHIFT_M;
    out->support.shift_speed_m_s = SUPPORT_SHIFT_SPEED_M_S*k;
    out->support.swing_lift_m = SUPPORT_SWING_LIFT_M;
    out->support.step_forward_m = SUPPORT_STEP_FORWARD_M;
    out->support.foot_speed_m_s = SUPPORT_FOOT_SPEED_M_S*k;
    out->support.minimum_motion_s = SUPPORT_MINIMUM_MOTION_S/k;
    out->support.shift_hold_s = SUPPORT_SHIFT_HOLD_S/k;
    out->support.com_allowance_m = SUPPORT_COM_ALLOWANCE_M;
    out->support.correction_reserve_rad = SUPPORT_CORRECTION_RESERVE_DEG*r;
    for (int l=0;l<LEG_COUNT;l++) {
        out->support.trim_forward_m[l] = SUPPORT_TRIM_FORWARD_M[l];
        out->support.trim_left_m[l] = SUPPORT_TRIM_LEFT_M[l];
    }
    for (int k=0; k<2; k++) {
        out->attitude.kp[k] = ATTITUDE_KP[k];
        out->attitude.kd_s[k] = ATTITUDE_KD_S[k];
        out->attitude.ki_per_s[k] = ATTITUDE_KI_PER_S[k];
        out->attitude.max_correction_rad[k] = ATTITUDE_MAX_CORRECTION_DEG[k]*r;
        out->attitude.max_rate_rad_s[k] = ATTITUDE_MAX_RATE_DEG_S[k]*r;
        out->attitude.max_integral_rad[k] = ATTITUDE_MAX_INTEGRAL_DEG[k]*r;
    }
}
