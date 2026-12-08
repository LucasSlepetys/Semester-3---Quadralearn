#include "odometry.h"
#include "anchor_manager/anchor_manager.h"
#include "yaw_estimator/yaw_estimator.h"
#include "position_estimator/position_estimator.h"
#include "math_transforms/math_transforms.h"
#include <math.h>
#include <string.h>

typedef struct
{
    bool is_initialized;
    bool is_reset;
    OdometryConfig config;
    PoseSnapshot latest_pose;
    AnchorManager anchors;
    YawEstimator yaw_est;
} OdometryState;

static OdometryState g_odom;

static bool validate_config(const OdometryConfig *cfg)
{
    if (cfg == NULL)
    {
        return false;
    }
    if (!isfinite(cfg->foot_pos_variance_m2) ||
        !isfinite(cfg->imu_yaw_process_noise_rad2) ||
        !isfinite(cfg->yaw_variance_floor_rad2) ||
        !isfinite(cfg->min_stance_spread) ||
        !isfinite(cfg->slip_residual_threshold_m) ||
        !isfinite(cfg->slip_variance_inflation))
    {
        return false;
    }
    if (!(cfg->foot_pos_variance_m2 > 0.0) ||
        !(cfg->imu_yaw_process_noise_rad2 >= 0.0) ||
        !(cfg->yaw_variance_floor_rad2 > 0.0) ||
        !(cfg->min_stance_spread > 0.0) ||
        !(cfg->slip_residual_threshold_m > 0.0) ||
        !(cfg->slip_variance_inflation >= 1.0))
    {
        return false;
    }
    return true;
}

static bool validate_input(const OdometryInput *input)
{
    int i;

    if (input == NULL)
    {
        return false;
    }
    if (!isfinite(input->imu.roll_rad) ||
        !isfinite(input->imu.pitch_rad) ||
        !isfinite(input->imu.yaw_rad) ||
        !isfinite(input->timestamp_s))
    {
        return false;
    }
    for (i = 0; i < NUM_LEGS; ++i)
    {
        if (!isfinite(input->foot_pos_body[i].x) ||
            !isfinite(input->foot_pos_body[i].y) ||
            !isfinite(input->foot_pos_body[i].z))
        {
            return false;
        }
        if ((input->leg_state[i] != STANCE) && (input->leg_state[i] != SWING))
        {
            return false;
        }
    }
    return true;
}

OdometryStatus init_odometry(OdometryConfig config)
{
    if (!validate_config(&config))
    {
        return INVALID_INPUT;
    }

    g_odom.config = config;
    g_odom.is_initialized = true;
    g_odom.is_reset = false;
    memset(&g_odom.latest_pose, 0, sizeof(g_odom.latest_pose));
    anchor_manager_clear(&g_odom.anchors);
    memset(&g_odom.yaw_est, 0, sizeof(g_odom.yaw_est));

    return OK;
}

OdometryStatus reset_odometry(OdometryInput input)
{
    double z0;

    if (!g_odom.is_initialized)
    {
        return NOT_INITIALIZED;
    }
    if (!validate_input(&input))
    {
        return INVALID_INPUT;
    }

    z0 = anchor_manager_reset(&g_odom.anchors,
                              input.imu.roll_rad,
                              input.imu.pitch_rad,
                              input.foot_pos_body,
                              input.leg_state,
                              input.transition_count);

    yaw_estimator_reset(&g_odom.yaw_est, &g_odom.config, input.imu.yaw_rad);

    g_odom.latest_pose.x = 0.0;
    g_odom.latest_pose.y = 0.0;
    g_odom.latest_pose.z = z0;
    g_odom.latest_pose.roll = input.imu.roll_rad;
    g_odom.latest_pose.pitch = input.imu.pitch_rad;
    g_odom.latest_pose.yaw = 0.0;
    g_odom.latest_pose.timestamp_s = input.timestamp_s;

    g_odom.is_reset = true;

    return OK;
}

OdometryStatus update_odometry(OdometryInput input)
{
    bool active_mask[NUM_LEGS];
    int active_count;
    int i;
    Vec3 leveled_feet[NUM_LEGS];
    Vec3 prev_pos;
    Vec3 pos_k;
    double yaw_k;
    Mat3 r_tilt;
    Mat3 o_r_b_freeze;
    Mat3 o_r_b;

    if (!g_odom.is_initialized || !g_odom.is_reset)
    {
        return NOT_INITIALIZED;
    }

    if (!validate_input(&input))
    {
        return INVALID_INPUT;
    }

    active_count = anchor_manager_prepare_tick(&g_odom.anchors,
                                               input.leg_state,
                                               input.transition_count,
                                               active_mask);

    r_tilt = mat3_r_tilt(input.imu.roll_rad, input.imu.pitch_rad);

    prev_pos = vec3_make(g_odom.latest_pose.x,
                         g_odom.latest_pose.y,
                         g_odom.latest_pose.z);

    if (active_count < 2)
    {
        o_r_b_freeze = mat3_mul(mat3_r_z(g_odom.latest_pose.yaw), r_tilt);

        anchor_manager_finalize_tick(&g_odom.anchors,
                                     prev_pos,
                                     o_r_b_freeze,
                                     input.foot_pos_body,
                                     input.leg_state,
                                     input.transition_count);

        yaw_estimator_freeze_tick(&g_odom.yaw_est, input.imu.yaw_rad);

        return INSUFFICIENT_STANCE_LEGS;
    }

    for (i = 0; i < NUM_LEGS; ++i)
    {
        if (active_mask[i])
        {
            leveled_feet[i] = mat3_mul_vec3(r_tilt, input.foot_pos_body[i]);
        }
        else
        {
            leveled_feet[i] = vec3_make(0.0, 0.0, 0.0);
        }
    }

    yaw_estimator_update(&g_odom.yaw_est,
                         &g_odom.config,
                         g_odom.anchors.anchors,
                         leveled_feet,
                         active_mask,
                         input.imu.yaw_rad);
    yaw_k = g_odom.yaw_est.yaw_rad;

    pos_k = prev_pos;
    position_estimator_update(&g_odom.config,
                              g_odom.anchors.anchors,
                              leveled_feet,
                              active_mask,
                              yaw_k,
                              prev_pos,
                              &pos_k);

    o_r_b = mat3_mul(mat3_r_z(yaw_k), r_tilt);
    anchor_manager_finalize_tick(&g_odom.anchors,
                                 pos_k,
                                 o_r_b,
                                 input.foot_pos_body,
                                 input.leg_state,
                                 input.transition_count);

    g_odom.latest_pose.x = pos_k.x;
    g_odom.latest_pose.y = pos_k.y;
    g_odom.latest_pose.z = pos_k.z;
    g_odom.latest_pose.roll = input.imu.roll_rad;
    g_odom.latest_pose.pitch = input.imu.pitch_rad;
    g_odom.latest_pose.yaw = yaw_k;
    g_odom.latest_pose.timestamp_s = input.timestamp_s;

    return OK;
}

PoseSnapshot get_pose_snapshot(void)
{
    return g_odom.latest_pose;
}