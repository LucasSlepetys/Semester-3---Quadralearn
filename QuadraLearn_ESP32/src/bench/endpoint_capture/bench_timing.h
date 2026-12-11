/* Bench-only measurements; no deadlines, fault actions or PWM decisions here. */
#ifndef QUADRALEARN_BENCH_TIMING_H
#define QUADRALEARN_BENCH_TIMING_H
#include "servo_feedback.h"
typedef struct {
    uint64_t sampled_updates;
    double sampled_update_mean_us;
    uint64_t update_max_us;
    double successful_samples_per_s;
    uint64_t interval_us[LEG_COUNT][JOINT_COUNT];
    uint64_t max_interval_us[LEG_COUNT][JOINT_COUNT];
} BenchTiming;
void bench_timing_observe(uint64_t begin_us, uint64_t end_us, const FeedbackDiagnosticSnapshot *data);
const BenchTiming *bench_timing_get(void);
#endif
