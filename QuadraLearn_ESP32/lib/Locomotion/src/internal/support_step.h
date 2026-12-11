/* Shared smooth body/foot path and cooperative preview. No hardware or JSON. */
#ifndef QUADRALEARN_SUPPORT_STEP_H
#define QUADRALEARN_SUPPORT_STEP_H
#include "locomotion_trial.h"
#include "support_shift.h"

typedef struct {
    double body_xy_W_m[2], foot_bottom_W_m[LEG_COUNT][3];
    SupportStepPhase phase;
    unsigned support_mask;
} SupportStepPose;
typedef struct {
    LegId leg;
    SupportStepMode mode;
    PostureCommand reference;
    SupportShiftSettings settings;
    SupportShiftPlan shift;
    double heading_rad, start_body_xy_W_m[2], initial_feet_W_m[LEG_COUNT][3];
    double duration_s[6], elapsed_s;
    int landing_only;
} SupportStepMotion;
typedef struct {
    unsigned index, total, intervals;
    double held_correction_rad[2], min_headroom_rad, peak_rate_rad_s;
    double previous_time_s[9];
    JointAngles previous[9];
    int has_previous[9];
} SupportStepPreview;

//Validate physical settings; the bench separately advertises editable bounds.
int support_step_settings_valid(const SupportShiftSettings *settings);
//Build a smooth plan from current planned pose; stable reference origin avoids trim accumulation.
RequestResult support_step_begin(const LocomotionConfig *config, const SupportShiftSettings *settings,
    const SupportStepTiming *timing, LegId leg, SupportStepMode mode, const PostureCommand *reference,
    const double current_body_xy_W_m[2], double heading_rad, const double feet_W_m[LEG_COUNT][3],
    const double held_correction_rad[2], SupportStepMotion *out);
//New vertical landing from a held pose; x/y and reference height remain fixed.
void support_step_land(const SupportStepMotion *previous,
    const SupportStepPose *held, SupportStepMotion *out);
//Pure time sample. Contacts and transitions are planned, never sensor-confirmed.
void support_step_sample(const SupportStepMotion *motion, double elapsed_s, SupportStepPose *out);
//Check shared IK/joint bounds and phase-appropriate support at the corrected orientation.
RequestResult support_step_check(const LocomotionConfig *config, const SupportStepMotion *motion,
    const SupportStepPose *pose, const PostureCommand *corrected, JointAngles *out,
    double *margin_m, double com_W_m[3]);
void support_step_preview_begin(const SupportStepTiming *timing, const double correction_rad[2], SupportStepPreview *out);
//Evaluate one sample/attitude variant only. done=true means all sampled checks passed.
RequestResult support_step_preview_next(const LocomotionConfig *config, SupportStepMotion *motion,
    SupportStepPreview *preview, bool *done);
double support_step_duration(const SupportStepMotion *motion);
#endif
