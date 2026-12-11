/* Private grounded posture controller. No hardware, sensor reads or communication. */
#ifndef QUADRALEARN_POSTURE_CONTROLLER_H
#define QUADRALEARN_POSTURE_CONTROLLER_H
#include "locomotion_settings.h"

typedef struct {
    PostureCommand current, goal;
    double foot_bottom_W_m[LEG_COUNT][3];
    double body_xy_W_m[2], heading_rad; /**< Preserve translation after a support trial. */
    double coefficient[3][6], velocity[3];
    double elapsed_s, duration_s;
    uint64_t updated_at_us;
    JointAngles targets;
    int valid, active;
} PostureController;

//Capture planned contacts and the prepared geometric posture, not new feedback.
RequestResult posture_controller_initialize(PostureController *state,
    const LocomotionConfig *config, const PostureCommand *initial, uint64_t now_us);
//Validate before replacing the curve; preserve the current planned position/rate.
RequestResult posture_controller_set_target(PostureController *state,
    const LocomotionConfig *config, const PostureCommand *goal, uint64_t now_us);
//Advance one checked candidate; a rejection leaves state and output unchanged.
RequestResult posture_controller_update(PostureController *state,
    const LocomotionConfig *config, uint64_t now_us, JointAngles *out);
//Evaluate once with common progress scaling; caller may retry a smaller step.
RequestResult posture_controller_sample(PostureController *state,
    const LocomotionConfig *config, uint64_t now_us, double progress_scale, JointAngles *out);
//Freeze the planned pose; this never disables PWM.
void posture_controller_hold(PostureController *state);
#endif
