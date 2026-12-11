/* Private crawl geometry: W feet are bottoms; travel excludes support sway. */
#ifndef QUADRALEARN_CRAWL_PLAN_H
#define QUADRALEARN_CRAWL_PLAN_H
#include "locomotion_settings.h"

typedef struct {
    double reference_xy_W_m[2], body_xy_W_m[2], heading_rad;
    double foot_bottom_W_m[LEG_COUNT][3];
    unsigned support_mask;
} CrawlPose;
typedef enum { CRAWL_WALK_STEP, CRAWL_RETURN_STEP, CRAWL_BODY_HOME, CRAWL_LAND_ONLY } CrawlPlanKind;
typedef struct {
    CrawlPose from, to;
    PostureCommand posture;
    LegId leg;
    CrawlPlanKind kind;
    double duration_s[5]; /**< Transfer, hold, lift, move, lower. */
    double lift_height_m;
} CrawlPlan;

int crawl_settings_valid(const LocomotionConfig *config);
RequestResult crawl_motion_check(const LocomotionConfig *config, const MotionCommand *motion);
//Advance the heading-plane travel reference by a constant forward/yaw pair.
void crawl_travel(const double reference_xy[2], double heading_rad,
    const MotionCommand *motion, double duration_s, double out_xy[2], double *out_heading);
void crawl_nominal_foot(const LocomotionConfig *config, const CrawlPose *pose, LegId leg, double out[3]);
//Build a new four-foot transfer and one swing. Caller validates lookahead before use.
RequestResult crawl_plan_step(const LocomotionConfig *config, const CrawlPose *from,
    const PostureCommand *posture, const double correction[2], LegId leg,
    const MotionCommand *motion, bool returning, CrawlPlan *out);
void crawl_plan_home(const LocomotionConfig *config, const CrawlPose *from,
    const PostureCommand *posture, CrawlPlan *out);
void crawl_plan_land(const LocomotionConfig *config, const CrawlPose *from,
    const PostureCommand *posture, CrawlPlan *out);
double crawl_plan_duration(const CrawlPlan *plan);
void crawl_plan_sample(const CrawlPlan *plan, double elapsed_s, CrawlPose *out, CrawlPhase *phase);
//Same IK, installed limits and strict support thresholds as the single-leg trial.
RequestResult crawl_pose_check(const LocomotionConfig *config, const CrawlPose *pose,
    const PostureCommand *corrected, JointAngles *out, double *margin, double com[3]);
//One future point per call; never waits or advances physical targets.
RequestResult crawl_plan_check_next(const LocomotionConfig *config, const CrawlPlan *plan,
    const double correction[2], unsigned *cursor, bool *done);
#endif
