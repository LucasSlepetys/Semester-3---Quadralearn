/*
 * Crawl travel, nominal foot placement and smooth one-foot paths.
 * Planted feet stay fixed in W; horizontal body travel occurs with four feet down.
 * Support sway is separate from travel and never accumulates into forward distance.
 * Bounded lookahead reuses the same checks as each live target.
 */
#include "crawl_plan.h"
#include "support_shift.h"
#include "support_step.h"
#include "standing_posture.h"
#include "coordinate_transform.h"
#include <math.h>
#include <string.h>

static RequestResult result(LocoCode code)
{
    RequestResult r={};r.code=code;r.accepted=code==LOCO_OK;r.leg=LEG_NONE;r.joint=JOINT_NONE;return r;
}
int crawl_settings_valid(const LocomotionConfig *c)
{
    if (!c || !support_step_settings_valid(&c->support) || c->support.swing_lift_m<=0) return 0;
    const CrawlSettings *s=&c->crawl;
    const double positive[]={s->cycle_s,s->max_stride_m,s->max_cycle_yaw_rad,s->velocity_ramp_m_s2,
        s->yaw_ramp_rad_s2,s->body_yaw_speed_rad_s,s->nominal_tolerance_m,c->max_joint_speed_rad_s};
    for (unsigned k=0;k<sizeof(positive)/sizeof(*positive);k++)
        if (!isfinite(positive[k]) || positive[k]<=0) return 0;
    return s->lookahead_intervals>=2 && s->lookahead_intervals<=16
        && s->lookahead_points_per_update>=1 && s->lookahead_points_per_update<=8;
}
RequestResult crawl_motion_check(const LocomotionConfig *c, const MotionCommand *m)
{
    if (!crawl_settings_valid(c)) return result(LOCO_INVALID_CONFIGURATION);
    if (!m || !isfinite(m->forward_m_s) || !isfinite(m->yaw_rate_rad_s)) return result(LOCO_INVALID_ARGUMENT);
    double v=m->forward_m_s,w=m->yaw_rate_rad_s,T=c->crawl.cycle_s;
    if (fabs(v)*T>c->crawl.max_stride_m+1e-12 || fabs(w)*T>c->crawl.max_cycle_yaw_rad+1e-12)
        return result(LOCO_RATE_LIMIT);
    return result(LOCO_OK);
}
void crawl_travel(const double xy[2], double heading, const MotionCommand *motion,
    double duration, double out[2], double *out_heading)
{
    double v=motion->forward_m_s,w=motion->yaw_rate_rad_s,T=duration,psi=heading;
    double a=w*T,u=fabs(a)<1e-8 ? 1-a*a/24 : sin(a/2)/(a/2);
    out[0]=xy[0]+v*T*u*cos(psi+a/2);
    out[1]=xy[1]+v*T*u*sin(psi+a/2);
    *out_heading=psi+a;
}
void crawl_nominal_foot(const LocomotionConfig *c, const CrawlPose *p, LegId leg, double out[3])
{
    double x=c->nominal_foot_xy_m[leg][0],y=c->nominal_foot_xy_m[leg][1],psi=p->heading_rad;
    out[0]=p->reference_xy_W_m[0]+cos(psi)*x-sin(psi)*y;
    out[1]=p->reference_xy_W_m[1]+sin(psi)*x+cos(psi)*y;out[2]=0;
}
static double duration(double distance, double speed, double minimum)
{ return fabs(distance)<1e-12 ? 0 : fmax(minimum,1.875*fabs(distance)/speed); }
double crawl_plan_duration(const CrawlPlan *p)
{ double T=0;for(int k=0;k<5;k++) T+=p->duration_s[k];return T; }
RequestResult crawl_plan_step(const LocomotionConfig *c, const CrawlPose *from,
    const PostureCommand *posture, const double correction[2], LegId leg,
    const MotionCommand *motion, bool returning, CrawlPlan *out)
{
    if (!from || !posture || !correction || !out || leg<LEG_FL || leg>LEG_RR || from->support_mask!=15)
        return result(LOCO_INVALID_ARGUMENT);
    RequestResult r=crawl_motion_check(c,motion);if(!r.accepted) return r;
    CrawlPlan p={};p.from=p.to=*from;p.leg=leg;p.posture=*posture;
    p.kind=returning ? CRAWL_RETURN_STEP : CRAWL_WALK_STEP;
    double T=c->crawl.cycle_s/4;
    if (!returning) crawl_travel(from->reference_xy_W_m,from->heading_rad,motion,T,
        p.to.reference_xy_W_m,&p.to.heading_rad);
    SupportShiftInput in={};in.lifted_leg=leg;
    memcpy(in.foot_bottom_W_m,from->foot_bottom_W_m,sizeof(in.foot_bottom_W_m));
    memcpy(in.body_origin_W_m,p.to.reference_xy_W_m,sizeof(p.to.reference_xy_W_m));
    in.body_origin_W_m[2]=posture->height_m;
    double psi=p.to.heading_rad,phi=posture->roll_rad+correction[0],theta=posture->pitch_rad+correction[1];
    if (body_rotation_matrix(psi,theta,phi,in.body_to_world_rotation)!=KINEMATICS_OK) return result(LOCO_INVALID_ARGUMENT);
    const double *g=c->geometry->mass.com_B_m;
    double a=c->support.correction_reserve_rad,r_g=sqrt(g[0]*g[0]+g[1]*g[1]+g[2]*g[2]);
    in.margin_m=c->support.margin_m+c->support.com_allowance_m+4*r_g*sin(a/2);
    in.trim_forward_m=c->support.trim_forward_m[leg];in.trim_left_m=c->support.trim_left_m[leg];
    SupportShiftPlan shift;
    LocoCode code=support_shift_plan(c,&in,c->support.maximum_shift_m,&shift);
    if(code!=LOCO_OK) return result(code);
    memcpy(p.to.body_xy_W_m,shift.body_target_W_m,sizeof(p.to.body_xy_W_m));
    CrawlPose future=p.to;
    //Centre the coming three-slot stance about the future travel reference.
    if (!returning) crawl_travel(p.to.reference_xy_W_m,p.to.heading_rad,motion,1.5*T,
        future.reference_xy_W_m,&future.heading_rad);
    crawl_nominal_foot(c,&future,leg,p.to.foot_bottom_W_m[leg]);
    double dx=p.to.body_xy_W_m[0]-from->body_xy_W_m[0],dy=p.to.body_xy_W_m[1]-from->body_xy_W_m[1];
    double dpsi=p.to.heading_rad-from->heading_rad,t_min=c->support.minimum_motion_s;
    p.duration_s[0]=fmax(duration(hypot(dx,dy),c->support.shift_speed_m_s,t_min),
        duration(dpsi,c->crawl.body_yaw_speed_rad_s,t_min));
    p.duration_s[1]=c->support.shift_hold_s;p.lift_height_m=c->support.swing_lift_m;
    p.duration_s[2]=p.duration_s[4]=duration(p.lift_height_m,c->support.foot_speed_m_s,t_min);
    dx=p.to.foot_bottom_W_m[leg][0]-from->foot_bottom_W_m[leg][0];
    dy=p.to.foot_bottom_W_m[leg][1]-from->foot_bottom_W_m[leg][1];
    p.duration_s[3]=duration(hypot(dx,dy),c->support.foot_speed_m_s,t_min);
    if (!returning) p.duration_s[0]+=fmax(0,T-crawl_plan_duration(&p));
    *out=p;return result(LOCO_OK);
}
void crawl_plan_home(const LocomotionConfig *c, const CrawlPose *from, const PostureCommand *posture, CrawlPlan *out)
{
    CrawlPlan p={};p.from=p.to=*from;p.posture=*posture;p.leg=LEG_NONE;p.kind=CRAWL_BODY_HOME;
    memcpy(p.to.body_xy_W_m,from->reference_xy_W_m,sizeof(p.to.body_xy_W_m));
    double dx=p.to.body_xy_W_m[0]-from->body_xy_W_m[0],dy=p.to.body_xy_W_m[1]-from->body_xy_W_m[1];
    p.duration_s[0]=duration(hypot(dx,dy),c->support.shift_speed_m_s,c->support.minimum_motion_s);*out=p;
}
void crawl_plan_land(const LocomotionConfig *c, const CrawlPose *from, const PostureCommand *posture, CrawlPlan *out)
{
    CrawlPlan p={};p.from=p.to=*from;p.posture=*posture;p.leg=LEG_NONE;p.kind=CRAWL_LAND_ONLY;
    for(int l=0;l<LEG_COUNT;l++) if(!(from->support_mask&(1u<<l))) {
        p.leg=(LegId)l;p.to.foot_bottom_W_m[l][2]=0;
        p.duration_s[4]=duration(from->foot_bottom_W_m[l][2],c->support.foot_speed_m_s,c->support.minimum_motion_s);
    }
    p.to.support_mask=15;*out=p;
}
static double blend(double t,double T)
{ double u=T>0 ? fmax(0,fmin(1,t/T)) : 1;return u*u*u*(10+u*(-15+6*u)); }
void crawl_plan_sample(const CrawlPlan *p, double time, CrawlPose *out, CrawlPhase *phase)
{
    double s[5],start=0,t=fmax(0,time);int k_phase=5;
    for(int k=0;k<5;k++) {
        double T=p->duration_s[k];s[k]=blend(t-start,T);
        if(k_phase==5 && T>0 && t<start+T-1e-12) k_phase=k;
        start+=T;
    }
    static const CrawlPhase phases[]={CRAWL_TRANSFER,CRAWL_SHIFT_HOLD,CRAWL_LIFT,CRAWL_MOVE,CRAWL_LOWER,CRAWL_BOUNDARY};
    *phase=phases[k_phase];CrawlPose q=p->from;
    for(int k=0;k<2;k++) {
        q.reference_xy_W_m[k]=p->from.reference_xy_W_m[k]+s[0]*(p->to.reference_xy_W_m[k]-p->from.reference_xy_W_m[k]);
        q.body_xy_W_m[k]=p->from.body_xy_W_m[k]+s[0]*(p->to.body_xy_W_m[k]-p->from.body_xy_W_m[k]);
    }
    q.heading_rad=p->from.heading_rad+s[0]*(p->to.heading_rad-p->from.heading_rad);
    if (p->kind==CRAWL_BODY_HOME) *phase=k_phase==5 ? CRAWL_COMPLETE : CRAWL_RETURN_BODY;
    else if(p->leg!=LEG_NONE) {
        double *f=q.foot_bottom_W_m[p->leg];
        if(p->kind==CRAWL_LAND_ONLY) f[2]=p->from.foot_bottom_W_m[p->leg][2]*(1-s[4]);
        else {
            for(int k=0;k<2;k++) f[k]+=s[3]*(p->to.foot_bottom_W_m[p->leg][k]-f[k]);
            f[2]=p->lift_height_m*s[2]*(1-s[4]);
        }
        q.support_mask=(k_phase>=2 && k_phase<5) ? 15u^(1u<<p->leg) : 15;
    }
    if(k_phase==5) q=p->to;
    *out=q;
}
RequestResult crawl_pose_check(const LocomotionConfig *c, const CrawlPose *pose,
    const PostureCommand *corrected, JointAngles *out, double *margin, double com[3])
{
    SupportStepMotion m={};m.reference=*corrected;m.settings=c->support;m.heading_rad=pose->heading_rad;
    SupportStepPose p={};p.support_mask=pose->support_mask;
    memcpy(p.body_xy_W_m,pose->body_xy_W_m,sizeof(p.body_xy_W_m));
    memcpy(p.foot_bottom_W_m,pose->foot_bottom_W_m,sizeof(p.foot_bottom_W_m));
    return support_step_check(c,&m,&p,corrected,out,margin,com);
}
RequestResult crawl_plan_check_next(const LocomotionConfig *c, const CrawlPlan *p,
    const double correction[2], unsigned *cursor, bool *done)
{
    unsigned N=c->crawl.lookahead_intervals,index=*cursor/5,variant=*cursor%5;
    unsigned phase=index/(N+1),sample=index%(N+1);
    *done=false;if(phase>=5) { *done=true;return result(LOCO_OK); }
    double t=0;for(unsigned k=0;k<phase;k++) t+=p->duration_s[k];
    t+=p->duration_s[phase]*sample/N;
    CrawlPose pose;CrawlPhase ignored;crawl_plan_sample(p,t,&pose,&ignored);
    PostureCommand corrected=p->posture;
    static const int offsets[5][2]={{0,0},{-1,-1},{-1,1},{1,-1},{1,1}};
    double a=c->support.correction_reserve_rad;
    corrected.roll_rad+=correction[0]+offsets[variant][0]*a;
    corrected.pitch_rad+=correction[1]+offsets[variant][1]*a;
    JointAngles q;RequestResult r=crawl_pose_check(c,&pose,&corrected,&q,NULL,NULL);
    if(r.accepted) { ++*cursor;*done=*cursor>=5*(N+1)*5; }
    return r;
}
