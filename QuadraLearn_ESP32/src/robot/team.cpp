/*
 * Empty integration point for the team's modules.
 * Main passes the latest feedback, IMU and locomotion status copies.
 * Add short, non-blocking work here; the runtime owns service updates.
 */
#include "team.h"
#include "odometry_service.h"
#include <esp_timer.h>

void team_update(const JointFeedbackSnapshot *feedback,
                 const ImuSnapshot *imu,
                 const LocomotionStatus *walking)
{
    odometry_service_update(feedback, imu, walking, (uint64_t)esp_timer_get_time());
}
