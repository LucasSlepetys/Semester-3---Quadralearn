/*
 * Isolates standalone Odometry headers (LEG_FL..RR, ImuReading, OK)
 * from the ESP32 baseline RobotTypes headers.
 */
#include "odometry_core_bridge.h"
#include "../odometry.h"
#include <stddef.h>

static OdomCoreStatus map_status(OdometryStatus status)
{
    switch (status)
    {
    case OK:
        return ODOM_CORE_OK;
    case NOT_INITIALIZED:
        return ODOM_CORE_NOT_INITIALIZED;
    case INVALID_INPUT:
        return ODOM_CORE_INVALID_INPUT;
    case INSUFFICIENT_STANCE_LEGS:
        return ODOM_CORE_INSUFFICIENT_STANCE_LEGS;
    default:
        return ODOM_CORE_INVALID_INPUT;
    }
}

static OdometryInput map_input(const OdomCoreInput *in)
{
    OdometryInput out;
    out.imu.roll_rad = in->roll_rad;
    out.imu.pitch_rad = in->pitch_rad;
    out.imu.yaw_rad = in->yaw_rad;
    for (int i = 0; i < NUM_LEGS; ++i)
    {
        out.foot_pos_body[i] = vec3_make(
            in->foot_pos_body_m[i][0],
            in->foot_pos_body_m[i][1],
            in->foot_pos_body_m[i][2]);
        out.leg_state[i] = in->leg_is_swing[i] ? SWING : STANCE;
        out.transition_count[i] = in->transition_count[i];
    }
    out.timestamp_s = in->timestamp_s;
    return out;
}

OdomCoreStatus odom_core_init(const OdomCoreConfig *cfg)
{
    if (!cfg)
        return ODOM_CORE_INVALID_INPUT;
    OdometryConfig c;
    c.foot_pos_variance_m2 = cfg->foot_pos_variance_m2;
    c.imu_yaw_process_noise_rad2 = cfg->imu_yaw_process_noise_rad2;
    c.yaw_variance_floor_rad2 = cfg->yaw_variance_floor_rad2;
    c.min_stance_spread = cfg->min_stance_spread;
    c.slip_residual_threshold_m = cfg->slip_residual_threshold_m;
    c.slip_variance_inflation = cfg->slip_variance_inflation;
    return map_status(init_odometry(c));
}

OdomCoreStatus odom_core_reset(const OdomCoreInput *in)
{
    if (!in)
        return ODOM_CORE_INVALID_INPUT;
    return map_status(reset_odometry(map_input(in)));
}

OdomCoreStatus odom_core_update(const OdomCoreInput *in)
{
    if (!in)
        return ODOM_CORE_INVALID_INPUT;
    return map_status(update_odometry(map_input(in)));
}

void odom_core_get_pose(OdomCorePose *out)
{
    if (!out)
        return;
    PoseSnapshot p = get_pose_snapshot();
    out->x_m = p.x;
    out->y_m = p.y;
    out->z_m = p.z;
    out->roll_rad = p.roll;
    out->pitch_rad = p.pitch;
    out->yaw_rad = p.yaw;
    out->timestamp_s = p.timestamp_s;
}