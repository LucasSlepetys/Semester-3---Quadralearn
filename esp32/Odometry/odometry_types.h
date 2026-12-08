#ifndef ODOMETRY_TYPES_H
#define ODOMETRY_TYPES_H

#include "math_transforms/math_transforms.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define NUM_LEGS 4

    typedef enum
    {
        LEG_FL = 0,
        LEG_FR = 1,
        LEG_RL = 2,
        LEG_RR = 3
    } LegIndex;

    typedef enum
    {
        STANCE = 0,
        SWING = 1
    } LegContactState;

    typedef enum
    {
        OK = 0,
        NOT_INITIALIZED = 1,
        INVALID_INPUT = 2,
        INSUFFICIENT_STANCE_LEGS = 3
    } OdometryStatus;

    typedef struct
    {
        double foot_pos_variance_m2;
        double imu_yaw_process_noise_rad2;
        double yaw_variance_floor_rad2;
        double min_stance_spread;
        double slip_residual_threshold_m;
        double slip_variance_inflation;
    } OdometryConfig;

    typedef struct
    {
        double roll_rad;
        double pitch_rad;
        double yaw_rad;
    } ImuReading;

    typedef struct
    {
        ImuReading imu;
        Vec3 foot_pos_body[NUM_LEGS];
        LegContactState leg_state[NUM_LEGS];
        uint32_t transition_count[NUM_LEGS];
        double timestamp_s;
    } OdometryInput;

    typedef struct
    {
        double x;
        double y;
        double z;
        double roll;
        double pitch;
        double yaw;
        double timestamp_s;
    } PoseSnapshot;

#ifdef __cplusplus
}
#endif

#endif /* ODOMETRY_TYPES_H */
