#ifndef QUADRALEARN_ODOMETRY_CORE_BRIDGE_H
#define QUADRALEARN_ODOMETRY_CORE_BRIDGE_H

#include <stdint.h>

#define ODOM_CORE_NUM_LEGS 4

typedef enum
{
    ODOM_CORE_OK = 0,
    ODOM_CORE_NOT_INITIALIZED = 1,
    ODOM_CORE_INVALID_INPUT = 2,
    ODOM_CORE_INSUFFICIENT_STANCE_LEGS = 3
} OdomCoreStatus;

typedef struct
{
    double foot_pos_variance_m2;
    double imu_yaw_process_noise_rad2;
    double yaw_variance_floor_rad2;
    double min_stance_spread;
    double slip_residual_threshold_m;
    double slip_variance_inflation;
} OdomCoreConfig;

typedef struct
{
    double roll_rad;
    double pitch_rad;
    double yaw_rad;
    double foot_pos_body_m[ODOM_CORE_NUM_LEGS][3];
    int leg_is_swing[ODOM_CORE_NUM_LEGS]; /* 0 = STANCE, 1 = SWING */
    uint32_t transition_count[ODOM_CORE_NUM_LEGS];
    double timestamp_s;
} OdomCoreInput;

typedef struct
{
    double x_m;
    double y_m;
    double z_m;
    double roll_rad;
    double pitch_rad;
    double yaw_rad;
    double timestamp_s;
} OdomCorePose;

#ifdef __cplusplus
extern "C"
{
#endif

    OdomCoreStatus odom_core_init(const OdomCoreConfig *cfg);
    OdomCoreStatus odom_core_reset(const OdomCoreInput *in);
    OdomCoreStatus odom_core_update(const OdomCoreInput *in);
    void odom_core_get_pose(OdomCorePose *out);

#ifdef __cplusplus
}
#endif

#endif /* QUADRALEARN_ODOMETRY_CORE_BRIDGE_H */