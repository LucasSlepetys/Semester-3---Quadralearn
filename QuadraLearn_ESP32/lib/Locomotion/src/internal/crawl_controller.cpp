/*
 * One-leg-at-a-time crawl and explicit nominal-footprint return.
 * The controller retains travel, contacts and phase across live command changes.
 * Lookahead is incremental; an active path is never replaced during its swing.
 * It owns no sensor, serial or PWM calls. Locomotion commits after output acknowledgement.
 */
#include "crawl_controller.h"
#include <math.h>
#include <string.h>

static const LegId order[]={LEG_FR,LEG_RR,LEG_FL,LEG_RL};
static RequestResult ok(void)
{ RequestResult r={};r.accepted=true;r.code=LOCO_OK;r.leg=LEG_NONE;r.joint=JOINT_NONE;return r; }
static bool zero(const MotionCommand *m) { return m->forward_m_s==0 && m->yaw_rate_rad_s==0; }
void crawl_controller_initialize(CrawlController *s,const double body[2],double heading,const double feet[LEG_COUNT][3])
{
    memset(s,0,sizeof(*s));s->valid=true;s->phase=CRAWL_IDLE;
    memcpy(s->pose.reference_xy_W_m,body,sizeof(s->pose.reference_xy_W_m));
    crawl_controller_sync(s,body,heading,feet);
}
void crawl_controller_sync(CrawlController *s,const double body[2],double heading,const double feet[LEG_COUNT][3])
{
    memcpy(s->pose.body_xy_W_m,body,sizeof(s->pose.body_xy_W_m));s->pose.heading_rad=heading;
    memcpy(s->pose.foot_bottom_W_m,feet,sizeof(s->pose.foot_bottom_W_m));s->pose.support_mask=15;
}
static void check_begin(CrawlController *s,const double correction[2])
{
    s->check_cursor=0;s->checking=true;s->active=false;s->elapsed_s=0;s->phase=CRAWL_CHECKING;
    memcpy(s->checked_correction,correction,sizeof(s->checked_correction));
}
void crawl_controller_stop(CrawlController *s,bool explicit_stop)
{
    if(explicit_stop) { s->stopping=true;s->stop_complete=false;s->returned_mask=0; }
    else s->pause_pending=true;
    //An unstarted step may be discarded; planted contact positions remain unchanged.
    if(s->checking && s->plan.kind==CRAWL_WALK_STEP) {
        s->checking=false;s->active=false;s->phase=CRAWL_BOUNDARY;
    }
    //During transfer, finish the smooth body segment but never begin a new swing.
    if(s->active && s->plan.kind==CRAWL_WALK_STEP && s->pose.support_mask==15) {
        memcpy(s->plan.to.foot_bottom_W_m,s->plan.from.foot_bottom_W_m,sizeof(s->plan.to.foot_bottom_W_m));
        for(int k=1;k<5;k++) s->plan.duration_s[k]=0;
        s->plan.kind=CRAWL_LAND_ONLY;s->plan.leg=LEG_NONE;
    }
}
void crawl_controller_recover(CrawlController *s,const LocomotionConfig *c,
    const PostureCommand *posture,const double correction[2])
{
    s->stopping=true;s->pause_pending=false;s->stop_complete=false;s->returned_mask=0;
    s->smoothed_motion={0,0};s->applied_motion={0,0};
    crawl_plan_land(c,&s->pose,posture,&s->plan);check_begin(s,correction);
}
bool crawl_controller_at_nominal(const CrawlController *s,const LocomotionConfig *c)
{
    if(!s->valid || s->pose.support_mask!=15) return false;
    double e=c->crawl.nominal_tolerance_m;
    for(int l=0;l<LEG_COUNT;l++) {
        double p[3];crawl_nominal_foot(c,&s->pose,(LegId)l,p);
        if(hypot(p[0]-s->pose.foot_bottom_W_m[l][0],p[1]-s->pose.foot_bottom_W_m[l][1])>e) return false;
    }
    return hypot(s->pose.body_xy_W_m[0]-s->pose.reference_xy_W_m[0],
        s->pose.body_xy_W_m[1]-s->pose.reference_xy_W_m[1])<1e-8;
}
static double approach(double value,double goal,double change)
{ return value+fmax(-change,fmin(change,goal-value)); }
RequestResult crawl_controller_service(CrawlController *s,const LocomotionConfig *c,
    const PostureCommand *posture,const double correction[2],const MotionCommand *motion,bool start)
{
    if(s->checking) {
        bool done=false;
        RequestResult r=ok();
        //Bound the work without dropping preview samples or waiting for the whole path.
        for(unsigned n=0;n<c->crawl.lookahead_points_per_update && !done;n++) {
            r=crawl_plan_check_next(c,&s->plan,s->checked_correction,&s->check_cursor,&done);
            if(!r.accepted) { s->checking=false;return r; }
        }
        if(done) { s->checking=false;s->active=true;s->elapsed_s=0; }
        return r;
    }
    if(s->active) return ok();
    s->applied_motion={0,0};
    //Publish one acknowledged all-down boundary before considering the latest command.
    if(s->pause_pending) { s->pause_pending=false;s->phase=CRAWL_IDLE;return ok(); }
    if(s->stopping) {
        MotionCommand rest={0,0};
        for(unsigned n=0;n<4;n++) {
            LegId l=order[n];if(s->returned_mask&(1u<<l)) continue;
            double p[3];crawl_nominal_foot(c,&s->pose,l,p);
            if(hypot(p[0]-s->pose.foot_bottom_W_m[l][0],p[1]-s->pose.foot_bottom_W_m[l][1])<=c->crawl.nominal_tolerance_m) {
                s->returned_mask|=1u<<l;continue;
            }
            RequestResult r=crawl_plan_step(c,&s->pose,posture,correction,l,&rest,true,&s->plan);
            if(!r.accepted) return r;
            check_begin(s,correction);return r;
        }
        crawl_plan_home(c,&s->pose,posture,&s->plan);check_begin(s,correction);
        if(crawl_plan_duration(&s->plan)==0) { s->checking=false;s->active=true; }
        return ok();
    }
    if(!start || zero(motion)) { s->phase=CRAWL_IDLE;s->smoothed_motion={0,0};return ok(); }
    double T=c->crawl.cycle_s/4;
    MotionCommand m={approach(s->smoothed_motion.forward_m_s,motion->forward_m_s,c->crawl.velocity_ramp_m_s2*T),
        approach(s->smoothed_motion.yaw_rate_rad_s,motion->yaw_rate_rad_s,c->crawl.yaw_ramp_rad_s2*T)};
    RequestResult r=crawl_plan_step(c,&s->pose,posture,correction,order[s->next_leg],&m,false,&s->plan);
    if(!r.accepted) return r;
    s->smoothed_motion=m;check_begin(s,correction);return r;
}
void crawl_controller_advance(CrawlController *s,double dt,double wall_dt)
{
    s->applied_motion={0,0};if(!s->active) return;
    CrawlPose old=s->pose;
    s->elapsed_s=fmin(crawl_plan_duration(&s->plan),s->elapsed_s+dt);
    crawl_plan_sample(&s->plan,s->elapsed_s,&s->pose,&s->phase);
    double dx=s->pose.reference_xy_W_m[0]-old.reference_xy_W_m[0];
    double dy=s->pose.reference_xy_W_m[1]-old.reference_xy_W_m[1];
    double psi=(old.heading_rad+s->pose.heading_rad)/2;
    if(wall_dt>0) {
        s->applied_motion.forward_m_s=(dx*cos(psi)+dy*sin(psi))/wall_dt;
        s->applied_motion.yaw_rate_rad_s=(s->pose.heading_rad-old.heading_rad)/wall_dt;
    }
    if(s->elapsed_s<crawl_plan_duration(&s->plan)) return;
    s->active=false;
    if(s->plan.kind==CRAWL_WALK_STEP) {
        ++s->step_count;s->next_leg=(s->next_leg+1)%4;
        if(s->next_leg==0) ++s->cycle_count;
    } else if(s->plan.kind==CRAWL_RETURN_STEP) s->returned_mask|=1u<<s->plan.leg;
    else if(s->plan.kind==CRAWL_BODY_HOME) {
        s->stopping=false;s->stop_complete=true;s->next_leg=0;
        s->smoothed_motion={0,0};s->phase=CRAWL_COMPLETE;
    }
}
