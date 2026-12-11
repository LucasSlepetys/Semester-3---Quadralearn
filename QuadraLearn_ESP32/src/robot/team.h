/** Team integration point; receives read-only copies from main.cpp. */
#ifndef QUADRALEARN_TEAM_H
#define QUADRALEARN_TEAM_H
#include "servo_feedback.h"
#include "imu.h"
#include "locomotion.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Called after each runtime pass; currently does nothing.
 * Use these non-null snapshots during this call; check measurement quality/age.
 * Main refreshes the copies next pass. Return promptly; do not wait or reinitialize services.
 */
void team_update(const JointFeedbackSnapshot *feedback,
                 const ImuSnapshot *imu,
                 const LocomotionStatus *walking);

#ifdef __cplusplus
}
#endif
#endif
