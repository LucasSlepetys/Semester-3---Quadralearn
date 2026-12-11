/*
 * Measure full Feedback call duration and the intervals between successful samples.
 * Mean duration counts calls that acquired a new sample; maximum counts every call.
 * A read error is not counted as a successful sample. No timing failure stops anything.
 */
#include "bench_timing.h"
static BenchTiming timing;
static uint64_t previous_sample_us[LEG_COUNT][JOINT_COUNT];
static uint64_t duration_sum_us, rate_begin_us, rate_count;

void bench_timing_observe(uint64_t begin_us, uint64_t end_us, const FeedbackDiagnosticSnapshot *data)
{
    uint64_t duration = end_us - begin_us;
    if (duration > timing.update_max_us) timing.update_max_us = duration;
    int sampled = 0;
    for (int leg = 0; leg < LEG_COUNT; leg++) for (int joint = 0; joint < JOINT_COUNT; joint++) {
        uint64_t now = data->joint[leg][joint].newest_sample_at_us;
        uint64_t old = previous_sample_us[leg][joint];
        if (now == 0 || now == old) continue;
        if (old && now >= old) {
            uint64_t dt = now - old;
            timing.interval_us[leg][joint] = dt;
            if (dt > timing.max_interval_us[leg][joint]) timing.max_interval_us[leg][joint] = dt;
        }
        previous_sample_us[leg][joint] = now;
        sampled = 1;
        rate_count++;
    }
    if (sampled) {
        timing.sampled_updates++;
        duration_sum_us += duration;
        timing.sampled_update_mean_us = (double)duration_sum_us / timing.sampled_updates;
    }
    if (!rate_begin_us) rate_begin_us = end_us;
    if (end_us - rate_begin_us >= 1000000ULL) {
        timing.successful_samples_per_s = (double)rate_count * 1000000.0 / (end_us - rate_begin_us);
        rate_begin_us = end_us;
        rate_count = 0;
    }
}
const BenchTiming *bench_timing_get(void) { return &timing; }
