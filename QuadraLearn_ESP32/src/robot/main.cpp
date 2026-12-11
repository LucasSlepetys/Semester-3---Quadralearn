/*
 * Robot entry point: initialize once and keep the shared runtime updating.
 * Copy current snapshots for the team's modules after each runtime pass.
 * Movement requests and other team logic belong in team_update().
 */
#include <Arduino.h>
#include "robot_runtime.h"
#include "team.h"

static JointFeedbackSnapshot feedback;
static ImuSnapshot imu;
static LocomotionStatus walking;

void setup(void)
{
    robot_runtime_initialize();
}

void loop(void)
{
    robot_runtime_update();

    //Copies only; quality and original sample times remain unchanged.
    servo_feedback_get_snapshot(&feedback);
    imu_get_snapshot(&imu);
    locomotion_get_status(&walking);
    team_update(&feedback, &imu, &walking);
}
