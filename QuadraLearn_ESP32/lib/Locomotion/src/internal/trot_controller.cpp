// A walking trot: alternating diagonal swings separated by four-foot contact.
// Positions stay in W. Each foot is placed at the midpoint of its next stance.
// No live position feedback or attitude error is added to a target here.
#include "trot_controller.h"
#include "standing_posture.h"
#include "support_shift.h"
#include "coordinate_transform.h"
#include <math.h>
#include <string.h>

static RequestResult result(LocoCode code)
{
    RequestResult r={};
    r.accepted=code==LOCO_OK; r.code=code; r.leg=LEG_NONE; r.joint=JOINT_NONE;
    return r;
}
static const unsigned pairs[]={ (1u<<LEG_FL)|(1u<<LEG_RR), (1u<<LEG_FR)|(1u<<LEG_RL) };

RequestResult trot_motion_check(const LocomotionConfig *c,const MotionCommand *m)
{
    if (!m || !isfinite(m->forward_m_s) || !isfinite(m->yaw_rate_rad_s))
        return result(LOCO_INVALID_ARGUMENT);
    const TrotSettings &t=c->trot;
    const double positive[]={t.forward_m_s,t.yaw_rad_s,t.accel_m_s2,t.yaw_accel_rad_s2,
        t.joint_rate_rad_s,t.lift_m,t.min_joint_margin_rad,t.max_line_error_m,
        t.tilt_rad,t.tracking_error_rad};
    for (double v:positive) if (!isfinite(v) || v<=0) return result(LOCO_INVALID_CONFIGURATION);
    if (t.swing_frames<6 || t.swing_frames>TROT_MAX_FRAMES || t.overlap_frames<3 ||
        t.overlap_frames>TROT_MAX_FRAMES-t.swing_frames || !isfinite(t.trim_forward_m) ||
        !isfinite(t.trim_left_m) || !t.tracking_timeout_us || !t.max_run_us ||
        t.initial_percent<1 || t.initial_percent>100 || !c->attitude.enabled)
        return result(LOCO_INVALID_CONFIGURATION);
    // The preview assumes constant posture. Do not mix in an unplanned correction.
    for (int k=0;k<2;k++)
        if (c->attitude.kp[k] || c->attitude.kd_s[k] || c->attitude.ki_per_s[k])
            return result(LOCO_INVALID_CONFIGURATION);
    if (fabs(m->forward_m_s)>t.forward_m_s+1e-10 || fabs(m->yaw_rate_rad_s)>t.yaw_rad_s+1e-10)
        return result(LOCO_RATE_LIMIT);
    return result(LOCO_OK);
}

void trot_reset(TrotController *s)
{
    // Do not wipe several kB of dormant trajectory storage on each pause.
    s->running=s->preview=s->resume=false;
    s->live=s->tick=s->next_diagonal=0;
    s->previous={0,0};
}
static MotionCommand ramp_motion(const TrotSettings &t,const MotionCommand &last,
    MotionCommand goal,double seconds)
{
    // Forward travel and yaw add at the outside feet. Share a stride on curves
    // and preserve the requested radius. Straight runs and pivots get full travel.
    const double load=fabs(goal.forward_m_s)/t.forward_m_s+fabs(goal.yaw_rate_rad_s)/t.yaw_rad_s;
    if (load>1.0) {
        goal.forward_m_s/=load;
        goal.yaw_rate_rad_s/=load;
    }
    // Interpolate both axes together to stay inside that limit during changes
    // of direction, even when the two acceleration settings differ.
    const double dv=goal.forward_m_s-last.forward_m_s;
    const double dw=goal.yaw_rate_rad_s-last.yaw_rate_rad_s;
    const double steps=fmax(fabs(dv)/(seconds*t.accel_m_s2),fabs(dw)/(seconds*t.yaw_accel_rad_s2));
    if (steps<=1.0) return goal;
    return {last.forward_m_s+dv/steps,last.yaw_rate_rad_s+dw/steps};
}

static void begin_block(TrotBlock *b,const LocomotionConfig *c,const CrawlPose &from,
    const JointAngles &q,unsigned diagonal,const MotionCommand &desired)
{
    const TrotSettings &t=c->trot;
    b->frames[0].pose=from; b->frames[0].q=q;
    b->landing=from.support_mask!=15;
    b->diagonal=diagonal; b->checked=0; b->result=result(LOCO_OK);
    b->total=b->ticks=b->landing ? 6 : t.swing_frames+t.overlap_frames;
    const double dt=c->control_period_us*1e-6,H=b->total*dt;
    b->motion=desired;
    if (b->landing) { b->motion={0,0}; return; }
    CrawlPose future={};
    crawl_travel(from.reference_xy_W_m,from.heading_rad,&b->motion,H+0.5*t.swing_frames*dt,
        future.reference_xy_W_m,&future.heading_rad);
    const double co=cos(future.heading_rad),si=sin(future.heading_rad);
    for (int l=0;l<LEG_COUNT;l++) if (pairs[diagonal]&(1u<<l)) {
        double foot[3];
        crawl_nominal_foot(c,&future,(LegId)l,foot);
        b->landing_xy[l][0]=foot[0]+co*t.trim_forward_m-si*t.trim_left_m;
        b->landing_xy[l][1]=foot[1]+si*t.trim_forward_m+co*t.trim_left_m;
    }
}

// Continuous foot velocity with short acceleration ramps. A quintic over the
// entire swing instead has 1.875x mean peak speed and costs joint-rate margin.
static double slide(double u)
{
    const double a=0.20;
    if (u<a) return u*u/(2*a*(1-a));
    if (u>1-a) return 1-(1-u)*(1-u)/(2*a*(1-a));
    return (u-0.5*a)/(1-a);
}
static void trajectory(const TrotBlock &b,const LocomotionConfig *c,unsigned n,CrawlPose *p)
{
    const TrotSettings &t=c->trot;
    const CrawlPose &from=b.frames[0].pose;
    *p=from;
    if (b.landing) {
        const double u=double(n)/b.total;
        for (int l=0;l<LEG_COUNT;l++) p->foot_bottom_W_m[l][2]*=1-u*u*(3-2*u);
        if (n==b.total) p->support_mask=15;
        return;
    }
    crawl_travel(from.reference_xy_W_m,from.heading_rad,&b.motion,n*c->control_period_us*1e-6,
        p->reference_xy_W_m,&p->heading_rad);
    memcpy(p->body_xy_W_m,p->reference_xy_W_m,sizeof(p->body_xy_W_m));
    double u=fmin(1.0,double(n)/t.swing_frames),s=slide(u);
    for (int l=0;l<LEG_COUNT;l++) if (pairs[b.diagonal]&(1u<<l)) {
        double *f=p->foot_bottom_W_m[l];
        for (int k=0;k<2;k++) f[k]+=s*(b.landing_xy[l][k]-f[k]);
        f[2]=16*t.lift_m*u*u*(1-u)*(1-u);
    }
    p->support_mask=u<1 ? (15u ^ pairs[b.diagonal]) : 15u;
}

// Two contacts make a line, not a polygon. Limit offset and ensure the
// projected CoM lies between the contacts. This cannot prove dynamic balance.
static LocoCode support_check(const LocomotionConfig *c,const PostureCommand *base,const CrawlPose &p)
{
    double R[3][3],com[3],body[]={p.body_xy_W_m[0],p.body_xy_W_m[1],base->height_m};
    if (body_rotation_matrix(p.heading_rad,base->pitch_rad,base->roll_rad,R)!=KINEMATICS_OK ||
        support_com(c,body,R,com)!=LOCO_OK) return LOCO_SUPPORT_GEOMETRY;
    if (p.support_mask==15) {
        double margin=0;
        LocoCode code=support_margin(p.foot_bottom_W_m,15,com,&margin);
        if (code!=LOCO_OK) return code;
        return margin>=c->support.margin_m+c->support.com_allowance_m ? LOCO_OK : LOCO_SUPPORT_MARGIN;
    }
    bool left=p.support_mask==pairs[0];
    if (!left && p.support_mask!=pairs[1]) return LOCO_SUPPORT_GEOMETRY;
    const double *a=p.foot_bottom_W_m[left ? LEG_FL : LEG_FR];
    const double *b=p.foot_bottom_W_m[left ? LEG_RR : LEG_RL];
    double x=b[0]-a[0],y=b[1]-a[1],r=com[0]-a[0],s=com[1]-a[1];
    double d2=x*x+y*y,along=r*x+s*y,cross=r*y-s*x,e=c->trot.max_line_error_m;
    if (d2<1e-8 || fabs(a[2])>1e-8 || fabs(b[2])>1e-8) return LOCO_SUPPORT_GEOMETRY;
    return along>0 && along<d2 && cross*cross<=e*e*d2 ? LOCO_OK : LOCO_SUPPORT_MARGIN;
}

static RequestResult check_frame(TrotBlock *b,const LocomotionConfig *c,const PostureCommand *base)
{
    const unsigned i=++b->checked;
    TrotFrame &f=b->frames[i];
    trajectory(*b,c,i,&f.pose);
    LocoCode code=support_check(c,base,f.pose);
    if (code!=LOCO_OK) return result(code);
    RequestResult r=standing_calculate_targets_at_pose(c,base,f.pose.body_xy_W_m,
        f.pose.heading_rad,f.pose.foot_bottom_W_m,&f.q);
    if (!r.accepted) return r;
    const double bound=fmin(c->max_joint_speed_rad_s,c->trot.joint_rate_rad_s)*c->control_period_us*1e-6;
    double peak=0;
    for (int l=0;l<LEG_COUNT;l++) for (int j=0;j<JOINT_COUNT;j++) {
        const ServoJointLimits &lim=c->servos->joint[l][j].limits;
        double q=f.q.q_rad[l][j];
        if (fmin(q-lim.joint_min_rad,lim.joint_max_rad-q)<c->trot.min_joint_margin_rad) {
            r=result(LOCO_JOINT_LIMIT);r.leg=(LegId)l;r.joint=(JointId)j;
            return r;
        }
        peak=fmax(peak,fabs(q-b->frames[i-1].q.q_rad[l][j]));
    }
    // Stretch the whole diagonal in time. A delayed loop never skips samples.
    // Cap the stretch to avoid holding one diagonal for an unbounded interval.
    if (peak>2*bound) return result(LOCO_RATE_LIMIT);
    if (peak>bound) {
        unsigned ticks=(unsigned)ceil(b->total*peak/bound);
        if (ticks>b->ticks) b->ticks=ticks;
    }
    return r;
}
static bool same(MotionCommand a,MotionCommand b)
{ return fabs(a.forward_m_s-b.forward_m_s)<1e-9 && fabs(a.yaw_rate_rad_s-b.yaw_rate_rad_s)<1e-9; }

RequestResult trot_service(TrotController *s,const LocomotionConfig *c,const CrawlPose *pose,
    const JointAngles *q,const PostureCommand *base,const MotionCommand *request,bool stop)
{
    const MotionCommand rest={0,0};
    TrotBlock &current=s->bank[s->live];
    TrotBlock &next=s->bank[s->live^1u];
    if (stop) {
        if (s->running && !current.landing && s->tick==0) s->running=false;
        if (s->running) { s->preview=false;return result(LOCO_OK); }
        if (pose->support_mask==15) {
            s->preview=false;
            // Restart from rest after a pivot as well as a straight run.
            if (!same(s->previous,rest)) s->resume=true;
            return result(LOCO_OK);
        }
        // Recovery after a held fault. Lower both suspended feet vertically.
        if (s->preview && !next.landing) s->preview=false;
    }
    const MotionCommand &last=s->running ? current.motion : (s->resume ? rest : s->previous);
    const double H=(c->trot.swing_frames+c->trot.overlap_frames)*c->control_period_us*1e-6;
    MotionCommand desired=ramp_motion(c->trot,last,*request,H);
    // When reversing after a pause, replant the trailing pair under the body
    // before driving away from the support line left by the old direction.
    if (!s->running && s->resume && request->forward_m_s*s->previous.forward_m_s<0)
        desired=rest;
    // Never use a preview for an obsolete direction. Replanning cannot disturb
    // an airborne pair, even if a new command arrives on every Pi loop.
    if (s->preview && !next.landing && !same(next.motion,desired)) s->preview=false;
    if (!s->preview) {
        if (s->running) {
            const TrotFrame &end=current.frames[current.total];
            begin_block(&next,c,end.pose,end.q,current.diagonal^1u,desired);
        } else begin_block(&next,c,*pose,*q,s->next_diagonal,desired);
        s->preview=true;
    }
    if (next.result.accepted && next.checked<next.total) next.result=check_frame(&next,c,base);
    if (s->running) return result(LOCO_OK); // complete a checked landing before reporting a preview error
    if (!next.result.accepted) return next.result;
    if (next.checked==next.total) {
        s->live^=1u;s->tick=0;s->running=true;s->preview=false;s->resume=false;
    }
    return result(LOCO_OK);
}

void trot_sample(const TrotController *s,CrawlPose *p,JointAngles *q,CrawlPhase *phase)
{
    const TrotBlock &b=s->bank[s->live];
    unsigned numerator=(s->tick+1)*b.total;
    unsigned i=numerator/b.ticks;
    const TrotFrame &a=b.frames[i];
    *p=a.pose;*q=a.q;
    if (numerator%b.ticks) {
        const TrotFrame &z=b.frames[i+1];
        double f=double(numerator%b.ticks)/b.ticks;
        p->support_mask &= z.pose.support_mask;
        p->heading_rad+=f*(z.pose.heading_rad-p->heading_rad);
        for (int k=0;k<2;k++) {
            p->reference_xy_W_m[k]+=f*(z.pose.reference_xy_W_m[k]-p->reference_xy_W_m[k]);
            p->body_xy_W_m[k]=p->reference_xy_W_m[k];
        }
        for (int l=0;l<LEG_COUNT;l++) {
            for (int k=0;k<3;k++)
                p->foot_bottom_W_m[l][k]+=f*(z.pose.foot_bottom_W_m[l][k]-p->foot_bottom_W_m[l][k]);
            for (int j=0;j<JOINT_COUNT;j++)
                q->q_rad[l][j]+=f*(z.q.q_rad[l][j]-q->q_rad[l][j]);
        }
    }
    *phase=b.landing ? CRAWL_LOWER : p->support_mask==15 ? CRAWL_TRANSFER : CRAWL_MOVE;
}
void trot_commit(TrotController *s)
{
    const TrotBlock &b=s->bank[s->live];
    if (++s->tick<b.ticks) return;
    s->running=false;
    if (!b.landing) s->next_diagonal=b.diagonal^1u;
    s->previous=b.motion;
}
