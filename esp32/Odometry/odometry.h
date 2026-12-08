#ifndef ODOMETRY_H
#define ODOMETRY_H

#include "odometry_types.h"

#ifdef __cplusplus
extern "C" {
#endif

OdometryStatus init_odometry(OdometryConfig config);
OdometryStatus reset_odometry(OdometryInput input);
OdometryStatus update_odometry(OdometryInput input);
PoseSnapshot get_pose_snapshot(void);

#ifdef __cplusplus
}
#endif

#endif /* ODOMETRY_H */
