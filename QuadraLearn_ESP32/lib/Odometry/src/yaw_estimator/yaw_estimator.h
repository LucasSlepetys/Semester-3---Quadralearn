#ifndef ODOMETRY_YAW_ESTIMATOR_H
#define ODOMETRY_YAW_ESTIMATOR_H

#include "../odometry_types.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

    typedef struct
    {
        double yaw_rad;
        double yaw_variance;
        double prev_imu_yaw;
    } YawEstimator;

    void yaw_estimator_reset(YawEstimator *est,
                             const OdometryConfig *config,
                             double imu_yaw_rad);

    void yaw_estimator_freeze_tick(YawEstimator *est, double imu_yaw_rad);

    bool yaw_estimator_update(YawEstimator *est,
                              const OdometryConfig *config,
                              const Vec3 anchors[NUM_LEGS],
                              const Vec3 leveled_feet[NUM_LEGS],
                              const bool active[NUM_LEGS],
                              double imu_yaw_rad);

#ifdef __cplusplus
}
#endif

#endif /* ODOMETRY_YAW_ESTIMATOR_H */
