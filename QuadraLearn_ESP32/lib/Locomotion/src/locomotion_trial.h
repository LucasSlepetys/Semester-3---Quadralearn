/** Finite support trial adapter. Only the bench application initializes this surface.
 * Shared calculations stay in Locomotion; normal walking commands keep their meaning.
 * No call reads sensors or writes PWM. Calls are serialized by the application.
 */
#ifndef QUADRALEARN_LOCOMOTION_TRIAL_H
#define QUADRALEARN_LOCOMOTION_TRIAL_H
#include "locomotion.h"
#include "locomotion_settings.h"

typedef enum { SUPPORT_SHIFT_ONLY, SUPPORT_LIFT_ONLY, SUPPORT_SMALL_STEP } SupportStepMode;
typedef enum { SUPPORT_IDLE, SUPPORT_CHECKING, SUPPORT_SHIFT, SUPPORT_SHIFT_HOLD,
    SUPPORT_LIFT, SUPPORT_RAISED_HOLD, SUPPORT_FORWARD, SUPPORT_LOWER,
    SUPPORT_COMPLETE, SUPPORT_PAUSED } SupportStepPhase;
typedef struct {
    double raised_hold_s; /**< Test observation pause; movement timing is shared. */
    unsigned preview_intervals; /**< Samples per motion phase; checked incrementally. */
} SupportStepTiming;
typedef struct {
    bool enabled, busy, paused, preview_only, all_feet_down;
    LegId leg;
    SupportStepMode mode;
    SupportStepPhase phase;
    OperationResult result;
    RequestResult last_result;
    uint32_t request_id;
    unsigned checked_samples, total_samples;
    PostureCommand reference; /**< Fixed requested posture for this attempt. */
    double body_origin_W_m[3], foot_bottom_W_m[LEG_COUNT][3];
    double automatic_shift_W_m[2], target_body_xy_W_m[2];
    double estimated_com_W_m[3], predicted_margin_m;
    double preview_min_joint_headroom_rad, planned_duration_s;
    SupportShiftSettings settings; /**< Accepted RAM values; edit only between attempts. */
    SupportStepTiming timing;
} SupportTrialStatus;

#ifdef __cplusplus
extern "C" {
#endif
//Enable the trial adapter with the same mutable settings record used by Locomotion.
LocoCode locomotion_trial_initialize(LocomotionConfig *shared_settings, const SupportStepTiming *timing);
//Update shared RAM settings while stopped; also used by walking. No movement or flash write.
RequestResult locomotion_trial_set_settings(const RequestContext *request, const SupportShiftSettings *settings,
    const SupportStepTiming *timing);
//Check the complete path cooperatively; execute=false checks without moving the planned pose.
RequestResult locomotion_trial_begin(const RequestContext *request, LegId leg, SupportStepMode mode, bool execute);
//Stop checking/shifting, or explicitly lower the moving foot at its current x/y, then hold.
RequestResult locomotion_trial_stop(const RequestContext *request);
//After a fault, check a new landing from the held pose; never resume the old step.
RequestResult locomotion_trial_recover_land(const RequestContext *request);
//Copy the latest trial record; reading does not advance, clear or resume anything.
void locomotion_trial_get_status(SupportTrialStatus *out);
#ifdef __cplusplus
}
#endif
#endif
