/*
 * Smooth fixed-height support shift and one-foot trial trajectory.
 * Shared transforms/IK and installed limits validate each complete joint target.
 * Preview is incremental; runtime still checks every candidate with live correction.
 * The trial adapter owns admission, faults and output acknowledgement.
 */
#include "support_step.h"
#include "standing_posture.h"
#include "coordinate_transform.h"
#include <math.h>
#include <string.h>

static RequestResult result(LocoCode code)
{
    RequestResult r={};r.code=code;r.accepted=code==LOCO_OK;r.leg=LEG_NONE;r.joint=JOINT_NONE;return r;
}
int support_step_settings_valid(const SupportShiftSettings *s)
{
    if (!s) return 0;
    const double positive[]={s->maximum_shift_m,s->shift_speed_m_s,s->foot_speed_m_s,s->minimum_motion_s};
    const double nonnegative[]={s->margin_m,s->swing_lift_m,s->com_allowance_m,s->correction_reserve_rad,s->shift_hold_s};
    for (unsigned i=0;i<sizeof(positive)/sizeof(*positive);i++) if (!isfinite(positive[i]) || positive[i]<=0) return 0;
    for (unsigned i=0;i<sizeof(nonnegative)/sizeof(*nonnegative);i++) if (!isfinite(nonnegative[i]) || nonnegative[i]<0) return 0;
    if (!isfinite(s->step_forward_m) || s->correction_reserve_rad>0.5) return 0;
    for (int l=0;l<LEG_COUNT;l++) if (!isfinite(s->trim_forward_m[l]) || !isfinite(s->trim_left_m[l])) return 0;
    return 1;
}
static double duration(double distance, double speed, double minimum)
{
    double d=fabs(distance),v=speed,T_min=minimum;
    return d<1e-12 ? 0 : fmax(T_min,1.875*d/v);
}
double support_step_duration(const SupportStepMotion *m)
{ double t=0;for(int k=0;k<6;k++) t+=m->duration_s[k];return t; }
RequestResult support_step_begin(const LocomotionConfig *c, const SupportShiftSettings *s,
    const SupportStepTiming *timing, LegId leg, SupportStepMode mode, const PostureCommand *ref,
    const double body[2], double heading, const double feet[LEG_COUNT][3],
    const double correction[2], SupportStepMotion *out)
{
    if (!c || !c->geometry || !s || !timing || !ref || !body || !feet || !correction || !out
        || leg<LEG_FL || leg>LEG_RR || mode<SUPPORT_SHIFT_ONLY || mode>SUPPORT_SMALL_STEP
        || !support_step_settings_valid(s)) return result(LOCO_INVALID_ARGUMENT);
    SupportStepMotion m={};m.leg=leg;m.mode=mode;m.reference=*ref;m.settings=*s;m.heading_rad=heading;
    memcpy(m.start_body_xy_W_m,body,sizeof(m.start_body_xy_W_m));
    memcpy(m.initial_feet_W_m,feet,sizeof(m.initial_feet_W_m));
    SupportShiftInput in={};in.lifted_leg=leg;memcpy(in.foot_bottom_W_m,feet,sizeof(in.foot_bottom_W_m));
    //Use the standing origin as the trim reference, so repeats do not add trim twice.
    in.body_origin_W_m[2]=ref->height_m;
    double phi=ref->roll_rad+correction[0],theta=ref->pitch_rad+correction[1],psi=heading;
    if (body_rotation_matrix(psi,theta,phi,in.body_to_world_rotation)!=KINEMATICS_OK) return result(LOCO_INVALID_ARGUMENT);
    const double *g=c->geometry->mass.com_B_m;
    double r=sqrt(g[0]*g[0]+g[1]*g[1]+g[2]*g[2]),a=s->correction_reserve_rad;
    double reserve=4*r*sin(a/2); //Bound CoM displacement from both reserved tilt axes.
    in.margin_m=s->margin_m+s->com_allowance_m+reserve;
    in.trim_forward_m=s->trim_forward_m[leg];in.trim_left_m=s->trim_left_m[leg];
    LocoCode code=support_shift_plan(c,&in,s->maximum_shift_m,&m.shift);
    if (code!=LOCO_OK) return result(code);
    double dx=m.shift.body_target_W_m[0]-body[0],dy=m.shift.body_target_W_m[1]-body[1];
    m.duration_s[0]=duration(hypot(dx,dy),s->shift_speed_m_s,s->minimum_motion_s);
    m.duration_s[1]=s->shift_hold_s;
    if (mode!=SUPPORT_SHIFT_ONLY) {
        if (s->swing_lift_m<=0) return result(LOCO_INVALID_ARGUMENT);
        m.duration_s[2]=m.duration_s[5]=duration(s->swing_lift_m,s->foot_speed_m_s,s->minimum_motion_s);
        m.duration_s[3]=timing->raised_hold_s;
        m.duration_s[4]=mode==SUPPORT_SMALL_STEP ? duration(s->step_forward_m,s->foot_speed_m_s,s->minimum_motion_s) : 0;
    }
    *out=m;return result(LOCO_OK);
}
static double blend(double t, double T)
{
    double u=T>0 ? fmax(0,fmin(1,t/T)) : 1;
    return u*u*u*(10+u*(-15+6*u));
}
void support_step_sample(const SupportStepMotion *m, double time, SupportStepPose *out)
{
    SupportStepPose p={};memcpy(p.foot_bottom_W_m,m->initial_feet_W_m,sizeof(p.foot_bottom_W_m));
    double t=fmax(0,time),start=0,s[6];int phase=6;
    for (int k=0;k<6;k++) {
        double T=m->duration_s[k];s[k]=blend(t-start,T);
        if (phase==6 && T>0 && t<start+T-1e-12) phase=k;
        start+=T;
    }
    static const SupportStepPhase names[]={SUPPORT_SHIFT,SUPPORT_SHIFT_HOLD,SUPPORT_LIFT,
        SUPPORT_RAISED_HOLD,SUPPORT_FORWARD,SUPPORT_LOWER,SUPPORT_COMPLETE};
    p.phase=names[phase];p.support_mask=15;
    for (int k=0;k<2;k++) {
        double b_s=m->start_body_xy_W_m[k],b_g=m->shift.body_target_W_m[k];
        p.body_xy_W_m[k]=b_s+s[0]*(b_g-b_s);
    }
    double *f=p.foot_bottom_W_m[m->leg];
    if (m->landing_only) {
        double z_s=m->initial_feet_W_m[m->leg][2];
        f[2]=z_s*(1-s[5]);
        if (phase!=6 && z_s>1e-9) p.support_mask^=1u<<m->leg;
    } else if (m->mode!=SUPPORT_SHIFT_ONLY) {
        double h=m->settings.swing_lift_m,d=m->mode==SUPPORT_SMALL_STEP ? m->settings.step_forward_m : 0;
        double psi=m->heading_rad;
        f[0]+=s[4]*d*cos(psi);f[1]+=s[4]*d*sin(psi);
        f[2]+=h*s[2]*(1-s[5]);
        if (phase>=2 && phase<6) p.support_mask^=1u<<m->leg;
    }
    *out=p;
}
void support_step_land(const SupportStepMotion *old,
    const SupportStepPose *held, SupportStepMotion *out)
{
    SupportStepMotion m=*old;m.elapsed_s=0;m.landing_only=1;
    memset(m.duration_s,0,sizeof(m.duration_s));
    memcpy(m.initial_feet_W_m,held->foot_bottom_W_m,sizeof(m.initial_feet_W_m));
    for (int k=0;k<2;k++) m.start_body_xy_W_m[k]=m.shift.body_target_W_m[k]=held->body_xy_W_m[k];
    m.duration_s[5]=duration(held->foot_bottom_W_m[m.leg][2],m.settings.foot_speed_m_s,m.settings.minimum_motion_s);
    *out=m;
}
RequestResult support_step_check(const LocomotionConfig *c, const SupportStepMotion *m,
    const SupportStepPose *pose, const PostureCommand *corrected, JointAngles *out,
    double *out_margin, double out_com[3])
{
    RequestResult r=standing_calculate_targets_at_pose(c,corrected,pose->body_xy_W_m,m->heading_rad,pose->foot_bottom_W_m,out);
    if (!r.accepted) return r;
    double b_W[3]={pose->body_xy_W_m[0],pose->body_xy_W_m[1],m->reference.height_m},R_WB[3][3],g_W[3],margin;
    double phi=corrected->roll_rad,theta=corrected->pitch_rad,psi=m->heading_rad;
    if (body_rotation_matrix(psi,theta,phi,R_WB)!=KINEMATICS_OK) return result(LOCO_INVALID_ARGUMENT);
    LocoCode code=support_com(c,b_W,R_WB,g_W);
    if (code==LOCO_OK) code=support_margin(pose->foot_bottom_W_m,pose->support_mask,g_W,&margin);
    if (code!=LOCO_OK) return result(code);
    double required=pose->support_mask==15 ? 0 : m->settings.margin_m+m->settings.com_allowance_m;
    if (margin<required-1e-9) return result(LOCO_SUPPORT_MARGIN);
    if (out_margin) *out_margin=margin;
    if (out_com) memcpy(out_com,g_W,sizeof(g_W));
    return r;
}
void support_step_preview_begin(const SupportStepTiming *t, const double correction[2], SupportStepPreview *out)
{
    memset(out,0,sizeof(*out));out->intervals=t->preview_intervals;
    out->total=6*(out->intervals+1)*9;out->min_headroom_rad=INFINITY;
    memcpy(out->held_correction_rad,correction,sizeof(out->held_correction_rad));
}
RequestResult support_step_preview_next(const LocomotionConfig *c, SupportStepMotion *m,
    SupportStepPreview *p, bool *done)
{
    *done=false;
    unsigned variant=p->index%9,point=p->index/9,phase=point/(p->intervals+1),sample=point%(p->intervals+1);
    double t=0;for(unsigned k=0;k<phase;k++) t+=m->duration_s[k];
    t+=m->duration_s[phase]*sample/p->intervals;
    SupportStepPose pose;support_step_sample(m,t,&pose);
    PostureCommand corrected=m->reference;
    static const int offsets[9][2]={{0,0},{-1,-1},{-1,0},{-1,1},{0,-1},{0,1},{1,-1},{1,0},{1,1}};
    double reserve=m->settings.correction_reserve_rad;
    corrected.roll_rad+=p->held_correction_rad[0]+offsets[variant][0]*reserve;
    corrected.pitch_rad+=p->held_correction_rad[1]+offsets[variant][1]*reserve;
    JointAngles q;
    RequestResult r=support_step_check(c,m,&pose,&corrected,&q,NULL,NULL);
    if (!r.accepted) return r;
    for(int l=0;l<LEG_COUNT;l++) for(int j=0;j<JOINT_COUNT;j++) {
        const ServoJointLimits *v=&c->servos->joint[l][j].limits;
        double a=q.q_rad[l][j];
        p->min_headroom_rad=fmin(p->min_headroom_rad,fmin(a-v->joint_min_rad,v->joint_max_rad-a));
        if (p->has_previous[variant] && t>p->previous_time_s[variant]+1e-12) {
            double dq=a-p->previous[variant].q_rad[l][j],dt=t-p->previous_time_s[variant];
            p->peak_rate_rad_s=fmax(p->peak_rate_rad_s,fabs(dq)/dt);
        }
    }
    p->previous[variant]=q;p->previous_time_s[variant]=t;p->has_previous[variant]=1;
    p->index++;
    if (p->index==p->total) {
        double scale=fmax(1,1.05*p->peak_rate_rad_s/c->max_joint_speed_rad_s);
        for(int k=0;k<6;k++) if(k!=1 && k!=3) m->duration_s[k]*=scale;
        *done=true;
    }
    return r;
}
