// Private two-bank planner. The output path only reads fully checked frames.
#ifndef QUADRALEARN_TROT_CONTROLLER_H
#define QUADRALEARN_TROT_CONTROLLER_H
#include "crawl_plan.h"

enum { TROT_MAX_FRAMES=24 };
struct TrotFrame {
    CrawlPose pose;
    JointAngles q;
};
struct TrotBlock {
    TrotFrame frames[TROT_MAX_FRAMES+1];
    double landing_xy[LEG_COUNT][2];
    MotionCommand motion;
    unsigned diagonal, total, checked, ticks;
    bool landing;
    RequestResult result;
};
struct TrotController {
    TrotBlock bank[2];
    unsigned live, tick, next_diagonal;
    bool running, preview, resume;
    MotionCommand previous;
};

RequestResult trot_motion_check(const LocomotionConfig *c, const MotionCommand *m);
void trot_reset(TrotController *s);
// Solve at most one four-leg frame per cooperative pass. Hold on all four
// during startup or underrun. A stop never promotes a speculative swing.
RequestResult trot_service(TrotController *s, const LocomotionConfig *c,
    const CrawlPose *pose, const JointAngles *q, const PostureCommand *base,
    const MotionCommand *request, bool stop);
// Read the next targets without advancing the live cursor.
void trot_sample(const TrotController *s, CrawlPose *pose, JointAngles *q, CrawlPhase *phase);
void trot_commit(TrotController *s);
#endif
