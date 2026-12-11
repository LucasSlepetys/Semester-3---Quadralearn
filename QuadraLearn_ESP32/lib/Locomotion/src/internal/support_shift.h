/* Shared support geometry. All positions are metres; W is the planned flat floor. */
#ifndef QUADRALEARN_SUPPORT_SHIFT_H
#define QUADRALEARN_SUPPORT_SHIFT_H
#include "locomotion_settings.h"

typedef struct {
    LegId lifted_leg;
    double foot_bottom_W_m[LEG_COUNT][3];
    double body_origin_W_m[3], body_to_world_rotation[3][3];
    double margin_m, trim_forward_m, trim_left_m;
} SupportShiftInput;
typedef struct {
    double body_target_W_m[3], automatic_shift_W_m[2], applied_shift_W_m[2];
    double predicted_margin_m;
    LegId supporting_legs[3];
} SupportShiftPlan;

//Project CoM inside the inset support triangle, then apply the horizontal trim.
LocoCode support_shift_plan(const LocomotionConfig *config,
    const SupportShiftInput *input, double maximum_shift_m, SupportShiftPlan *out);
//Signed distance to the nearest convex support edge; selected bits are planned contacts.
LocoCode support_margin(const double foot_bottom_W_m[LEG_COUNT][3], unsigned support_mask,
    const double com_W_m[3], double *out_margin_m);
//Transform the fixed configured CoM estimate; this is not a measured world position.
LocoCode support_com(const LocomotionConfig *config, const double body_origin_W_m[3],
    const double body_to_world_rotation[3][3], double out_com_W_m[3]);
#endif
