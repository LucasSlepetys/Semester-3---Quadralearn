/*
 * AI VALIDATION ONLY: sensor getters for isolated locomotion regression tests.
 * These tests supply their own locomotion inputs and never read real hardware.
 * The separate sensor protocol test supplies meaningful measured snapshots.
 */
#include "servo_feedback.h"
#include "imu.h"
#include <string.h>

void servo_feedback_get_snapshot(JointFeedbackSnapshot *out) { memset(out,0,sizeof(*out)); }
void imu_get_snapshot(ImuSnapshot *out) { memset(out,0,sizeof(*out)); }
