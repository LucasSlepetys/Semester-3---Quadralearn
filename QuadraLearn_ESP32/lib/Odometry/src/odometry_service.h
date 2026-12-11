/** ESP32 legged-inertial odometry service.
 * Consumes cached Feedback, IMU, FK and Locomotion snapshots in team_update().
 * Getters copy cached data; never reads hardware, acquires sensors or moves legs.
 */
#ifndef QUADRALEARN_ODOMETRY_SERVICE_H
#define QUADRALEARN_ODOMETRY_SERVICE_H

#include <stdint.h>
#include "servo_feedback.h"
#include "imu.h"
#include "locomotion.h"

typedef enum
{
    ODOM_SVC_UNINITIALIZED = 0,
    ODOM_SVC_WAITING_FOR_FLOOR = 1,
    ODOM_SVC_OK = 2,
    ODOM_SVC_INSUFFICIENT_STANCE_LEGS = 3,
    ODOM_SVC_INVALID_INPUT = 4
} OdometryServiceStatus;

typedef enum
{
    ODOM_RESET_OK = 0,
    ODOM_RESET_NOT_ON_FLOOR = 1,
    ODOM_RESET_SENSORS_UNAVAILABLE = 2,
    ODOM_RESET_FAILED = 3
} OdometryResetResult;

typedef struct
{
    double x_m;
    double y_m;
    double z_m;
    double roll_rad;
    double pitch_rad;
    double yaw_rad;
    MeasurementQuality quality;
    OdometryServiceStatus status;
    uint32_t reset_epoch;
    uint64_t sampled_at_us;
} OdometrySnapshot;

#ifdef __cplusplus
extern "C"
{
#endif

    /** Initialize once with default bench tuning parameters. Returns 1 on success. */
    int odometry_service_initialize(void);

    /** Advance odometry in bounded steps from team_update(); paced to ~50 Hz. */
    void odometry_service_update(const JointFeedbackSnapshot *feedback,
                                 const ImuSnapshot *imu,
                                 const LocomotionStatus *walking,
                                 uint64_t now_us);

    /** Zero the local odometry frame O immediately using cached sensor snapshots. */
    OdometryResetResult odometry_service_reset(uint64_t now_us);

    /** Copy the latest cached odometry snapshot without side effects. */
    void odometry_service_get_snapshot(OdometrySnapshot *out);

#ifdef __cplusplus
}
#endif

#endif /* QUADRALEARN_ODOMETRY_SERVICE_H */