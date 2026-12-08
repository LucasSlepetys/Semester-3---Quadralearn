#ifndef ODOMETRY_POSITION_ESTIMATOR_H
#define ODOMETRY_POSITION_ESTIMATOR_H

#include "../odometry_types.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

    bool position_estimator_update(const OdometryConfig *config,
                                   const Vec3 anchors[NUM_LEGS],
                                   const Vec3 leveled_feet[NUM_LEGS],
                                   const bool active[NUM_LEGS],
                                   double yaw_rad,
                                   Vec3 prev_body_pos,
                                   Vec3 *out_body_pos);

#ifdef __cplusplus
}
#endif

#endif /* ODOMETRY_POSITION_ESTIMATOR_H */
