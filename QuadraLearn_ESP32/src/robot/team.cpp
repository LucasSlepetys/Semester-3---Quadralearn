/*
 * Empty integration point for the team's modules.
 * Main passes the latest feedback, IMU and locomotion status copies.
 * Add short, non-blocking work here; the runtime owns service updates.
 */
#include "team.h"
#include "hardware_settings.h"
#include "luna_service.h"
#include "odometry_service.h"
#include <esp_timer.h>

static int luna_init_attempted = 0;

void team_update(const JointFeedbackSnapshot *feedback,
                 const ImuSnapshot *imu,
                 const LocomotionStatus *walking)
{
    uint64_t now_us = (uint64_t)esp_timer_get_time();
    if (!luna_init_attempted) {
        luna_init_attempted = 1;
        (void)luna_service_initialize(&ROBOT_LUNA_SETTINGS);
    }
    odometry_service_update(feedback, imu, walking, now_us);
    luna_service_update(imu, walking, now_us);
}
