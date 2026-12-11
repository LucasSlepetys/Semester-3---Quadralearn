/* Private crawl/return state. Only acknowledged candidates become the live state. */
#ifndef QUADRALEARN_CRAWL_CONTROLLER_H
#define QUADRALEARN_CRAWL_CONTROLLER_H
#include "crawl_plan.h"

typedef struct {
    CrawlPose pose;
    CrawlPlan plan;
    CrawlPhase phase;
    MotionCommand smoothed_motion, applied_motion;
    double elapsed_s, checked_correction[2];
    unsigned check_cursor, next_leg, returned_mask;
    uint32_t step_count, cycle_count;
    bool valid, active, checking, stopping, pause_pending, stop_complete;
} CrawlController;

//Capture planned standing contacts without assuming a new room origin.
void crawl_controller_initialize(CrawlController *state, const double body_xy[2],
    double heading, const double feet[LEG_COUNT][3]);
//Preserve the travelling reference when posture or a bench changes the held pose.
void crawl_controller_sync(CrawlController *state, const double body_xy[2],
    double heading, const double feet[LEG_COUNT][3]);
//Latch stop or zero pause; finish an existing swing without retargeting it.
void crawl_controller_stop(CrawlController *state, bool explicit_stop);
void crawl_controller_recover(CrawlController *state, const LocomotionConfig *config,
    const PostureCommand *posture, const double correction[2]);
//One bounded lookahead point; at a boundary build only the next step/return.
RequestResult crawl_controller_service(CrawlController *state, const LocomotionConfig *config,
    const PostureCommand *posture, const double correction[2], const MotionCommand *requested, bool start_active);
//Sample a candidate; caller applies common rate scaling and output acknowledgement.
void crawl_controller_advance(CrawlController *state, double step_s, double wall_dt_s);
bool crawl_controller_at_nominal(const CrawlController *state, const LocomotionConfig *config);
#endif
