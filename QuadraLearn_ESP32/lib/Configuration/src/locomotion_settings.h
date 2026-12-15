/** Shared locomotion settings; edit robot defaults in locomotion_settings.cpp.
 * Geometry and servo calibration keep their existing owners. Diagram: 18C.
 */
#ifndef QUADRALEARN_LOCOMOTION_SETTINGS_H
#define QUADRALEARN_LOCOMOTION_SETTINGS_H

#include "robot_geometry.h"
#include "servo_configuration.h"
#include "locomotion_types.h"

/** Roll/pitch correction limits; angles/rates use radians internally. Diagram: 20D. */
typedef struct {
    bool enabled; /**< Off only for explicit open-loop comparisons. */
    double kp[2], kd_s[2], ki_per_s[2]; /**< Roll, pitch; I starts at zero. */
    double max_correction_rad[2], max_rate_rad_s[2], max_integral_rad[2];
    uint64_t max_imu_age_us; /**< Each required orientation/gyro measurement. */
} AttitudeCorrectionSettings;

/** One support/foot-path settings record for walking, nominal return and single-leg trials. */
typedef struct {
    double margin_m; /**< Required predicted distance inward from every support edge. */
    double trim_forward_m[LEG_COUNT], trim_left_m[LEG_COUNT]; /**< Per-leg body shift trim. */
    double maximum_shift_m, shift_speed_m_s;
    double swing_lift_m, foot_speed_m_s;
    double minimum_motion_s, shift_hold_s; /**< Shared segment minimum and four-foot pause. */
    double step_forward_m; /**< Single-leg trial only; walking travel is velocity times cycle. */
    double com_allowance_m; /**< Additional horizontal allowance for the CoM estimate. */
    double correction_reserve_rad; /**< Preview around the held correction, not a new PID cap. */
} SupportShiftSettings;

/** Crawl/return timing and caps; geometry, PID and support calculations stay shared. */
typedef struct {
    double cycle_s; /**< Nominal time for four steps; rate limits may extend it. */
    double default_forward_m_s, default_yaw_rate_rad_s; /**< PC starting entries, not auto-start. */
    double max_stride_m, max_cycle_yaw_rad; /**< Bounds on speed times cycle_s. */
    double velocity_ramp_m_s2, yaw_ramp_rad_s2; /**< Update the next step's motion pair. */
    double body_yaw_speed_rad_s; /**< Peak heading speed during four-foot transfer. */
    double nominal_tolerance_m; /**< Skip return steps already this close. */
    unsigned lookahead_intervals; /**< Bounded samples per segment; runtime checks remain. */
    unsigned lookahead_points_per_update; /**< Small fixed work budget, no blocking rehearsal. */
} CrawlSettings;

/** Diagonal trot. Each frame is one 50 Hz command interval. */
typedef struct {
    unsigned swing_frames, overlap_frames;
    double lift_m, forward_m_s, yaw_rad_s;
    double accel_m_s2, yaw_accel_rad_s2, joint_rate_rad_s;
    double trim_forward_m, trim_left_m;
    double min_joint_margin_rad, max_line_error_m;
    double tilt_rad, tracking_error_rad;
    uint64_t tracking_timeout_us, max_run_us;
    unsigned initial_percent;
} TrotSettings;

/** Keep this record and its referenced configuration alive while Locomotion runs. */
typedef struct LocomotionConfig {
    const RobotGeometry *geometry;
    const ServoConfiguration *servos;
    double nominal_foot_xy_m[LEG_COUNT][2]; /**< Foot bottoms in the initial ground frame W. */
    PostureCommand initial_posture; /**< Chassis-origin height, roll and pitch. */
    uint64_t initial_feedback_max_age_us;
    uint64_t control_period_us;
    uint64_t max_update_gap_us;
    double max_joint_speed_rad_s; /**< Shared commanded cap for every locomotion stage. */
    double preparation_min_duration_s;
    double posture_height_speed_m_s;
    double posture_angle_speed_rad_s;
    double posture_min_duration_s;
    AttitudeCorrectionSettings attitude; /**< Grounded correction; no new sensor service. */
    TrotSettings trot;
    CrawlSettings crawl; /**< Shared repeating crawl and nominal restoration. */
    SupportShiftSettings support; /**< Shared shift and foot-path defaults. */
} LocomotionConfig;

#ifdef __cplusplus
extern "C" {
#endif
/** Resolve the chosen footprint from shared hip geometry; no hardware or movement. */
void locomotion_settings_prepare(LocomotionConfig *out, const ServoConfiguration *servos);
#ifdef __cplusplus
}
#endif

#endif
