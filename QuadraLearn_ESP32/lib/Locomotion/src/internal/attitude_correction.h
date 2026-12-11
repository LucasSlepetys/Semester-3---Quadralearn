/* Private body-attitude PID. Pure calculations; caller commits only applied candidates. */
#ifndef QUADRALEARN_ATTITUDE_CORRECTION_H
#define QUADRALEARN_ATTITUDE_CORRECTION_H
#include "locomotion_settings.h"
#include "imu.h"

typedef struct {
    double correction[2], integral[2], p[2], d[2];
    unsigned limit_flags[2];
    uint64_t updated_at_us;
    uint32_t reference_epoch;
    int epoch_known;
} AttitudeCorrection;

//Validate visible controller settings, including disabled configurations.
int attitude_correction_settings_valid(const AttitudeCorrectionSettings *settings);
//Inspect each required stream; expected_epoch=NULL allows explicit re-entry.
LocoCode attitude_correction_check(const AttitudeCorrectionSettings *settings,
    const ImuSnapshot *imu, uint64_t now_us, const uint32_t *expected_epoch,
    ImuProblemDetails *details);
//Start with zero correction only before the first grounded update.
void attitude_correction_initialize(AttitudeCorrection *state, uint64_t now_us);
//Freeze time; preserve the acknowledged correction and integral.
void attitude_correction_hold(AttitudeCorrection *state, uint64_t now_us);
//Calculate a candidate; progress_scale slows the complete movement for joint limits.
void attitude_correction_update(AttitudeCorrection *state,
    const AttitudeCorrectionSettings *settings, const PostureCommand *reference,
    const double reference_rate[3], const ImuSnapshot *imu, uint64_t now_us,
    double progress_scale, PostureCommand *corrected);
#endif
