/*
 * Grounded posture changes keep the planned foot bottoms fixed in W.
 * Smooth height/roll/pitch curves feed shared transforms and IK.
 * Rate limiting advances less along the same curve, never clips individual joints.
 * Locomotion uses a candidate copy and commits it after output acknowledgement.
 */
#include "posture_controller.h"
#include "standing_posture.h"
#include <math.h>
#include <string.h>

static RequestResult result(LocoCode code)
{
    RequestResult r = {};
    r.accepted = code==LOCO_OK; r.code = code; r.leg = LEG_NONE; r.joint = JOINT_NONE;
    return r;
}
static void values(const PostureCommand *posture, double out[3])
{ out[0]=posture->height_m; out[1]=posture->roll_rad; out[2]=posture->pitch_rad; }
static int settings_valid(const LocomotionConfig *c)
{
    return c && isfinite(c->posture_height_speed_m_s) && c->posture_height_speed_m_s>0
        && isfinite(c->posture_angle_speed_rad_s) && c->posture_angle_speed_rad_s>0
        && isfinite(c->posture_min_duration_s) && c->posture_min_duration_s>0
        && isfinite(c->max_joint_speed_rad_s) && c->max_joint_speed_rad_s>0;
}

RequestResult posture_controller_initialize(PostureController *state,
    const LocomotionConfig *config, const PostureCommand *initial, uint64_t now_us)
{
    if (!state || !initial || !settings_valid(config)) return result(LOCO_INVALID_CONFIGURATION);
    PostureController next = {};
    for (int l=0; l<LEG_COUNT; l++) for (int k=0; k<2; k++)
        next.foot_bottom_W_m[l][k] = config->nominal_foot_xy_m[l][k];
    RequestResult r = standing_calculate_targets_at_feet(config,initial,next.foot_bottom_W_m,&next.targets);
    if (!r.accepted) return r;
    next.current = next.goal = *initial; next.updated_at_us = now_us; next.valid = 1;
    *state = next;
    return r;
}

RequestResult posture_controller_set_target(PostureController *state,
    const LocomotionConfig *config, const PostureCommand *goal, uint64_t now_us)
{
    if (!state || !state->valid || !goal || !settings_valid(config)) return result(LOCO_INVALID_CONFIGURATION);
    JointAngles q_g;
    RequestResult r = standing_calculate_targets_at_pose(config,goal,state->body_xy_W_m,state->heading_rad,state->foot_bottom_W_m,&q_g);
    if (!r.accepted) return r;
    double x_s[3], x_g[3]; values(&state->current,x_s); values(goal,x_g);
    double v_max[3] = {config->posture_height_speed_m_s,
        config->posture_angle_speed_rad_s,config->posture_angle_speed_rad_s};
    double T = config->posture_min_duration_s;
    int moving = 0;
    for (int k=0; k<3; k++) {
        double d = x_g[k]-x_s[k];
        T = fmax(T,1.875*fabs(d)/v_max[k]);
        if (fabs(d)>1e-12 || fabs(state->velocity[k])>1e-12) moving = 1;
    }
    if (!isfinite(T)) return result(LOCO_INVALID_ARGUMENT);
    PostureController next = *state;
    for (int k=0; k<3; k++) {
        double d = x_g[k]-x_s[k], v = state->velocity[k]*T;
        double *a = next.coefficient[k];
        //Normalized-time quintic: preserve initial rate; finish with zero rate/acceleration.
        a[0]=x_s[k]; a[1]=v; a[2]=0;
        a[3]=10*d-6*v; a[4]=-15*d+8*v; a[5]=6*d-3*v;
        for (int n=0; n<6; n++) if (!isfinite(a[n])) return result(LOCO_INVALID_ARGUMENT);
    }
    next.goal = *goal; next.duration_s = T; next.elapsed_s = 0;
    next.updated_at_us = now_us; next.active = moving;
    *state = next;
    return r;
}

RequestResult posture_controller_sample(PostureController *state,
    const LocomotionConfig *config, uint64_t now_us, double progress_scale, JointAngles *out)
{
    if (!state || !state->valid || !out || !settings_valid(config)) return result(LOCO_INVALID_CONFIGURATION);
    if (!state->active) { state->updated_at_us=now_us; *out=state->targets; return result(LOCO_OK); }
    if (now_us<=state->updated_at_us || now_us-state->updated_at_us>config->max_update_gap_us)
        return result(LOCO_TIMING_ERROR);
    double dt = (now_us-state->updated_at_us)*1e-6;
    double T = state->duration_s, x_s[3]; values(&state->current,x_s);
    double v_max[3] = {config->posture_height_speed_m_s,
        config->posture_angle_speed_rad_s,config->posture_angle_speed_rad_s};
    double step = dt*progress_scale;
    {
        double t = fmin(T,state->elapsed_s+step), u = t/T, x[3], v[3];
        double scale = (t-state->elapsed_s)/dt;
        for (int k=0; k<3; k++) {
            const double *a = state->coefficient[k];
            x[k]=a[0]+u*(a[1]+u*(a[2]+u*(a[3]+u*(a[4]+u*a[5]))));
            v[k]=(a[1]+u*(2*a[2]+u*(3*a[3]+u*(4*a[4]+u*5*a[5]))))/T*scale;
        }
        PostureCommand pose = {x[0],x[1],x[2]};
        if (t>=T) { pose=state->goal; values(&pose,x); memset(v,0,sizeof(v)); }
        JointAngles q;
        RequestResult r = standing_calculate_targets_at_pose(config,&pose,state->body_xy_W_m,state->heading_rad,state->foot_bottom_W_m,&q);
        if (!r.accepted) return r;
        int rate_ok = 1;
        for (int k=0; k<3; k++)
            if (fabs(x[k]-x_s[k])>v_max[k]*dt+1e-12 || fabs(v[k])>v_max[k]+1e-12) rate_ok = 0;
        for (int l=0; l<LEG_COUNT; l++) for (int j=0; j<JOINT_COUNT; j++) {
            double dq = q.q_rad[l][j]-state->targets.q_rad[l][j];
            if (fabs(dq)>config->max_joint_speed_rad_s*dt+1e-12) rate_ok = 0;
        }
        if (!rate_ok) return result(LOCO_RATE_LIMIT);
        state->current=pose; state->targets=q; state->elapsed_s=t; state->updated_at_us=now_us;
        memcpy(state->velocity,v,sizeof(v)); state->active=t<T;
        *out=q; return r;
    }
}

RequestResult posture_controller_update(PostureController *state,
    const LocomotionConfig *config, uint64_t now_us, JointAngles *out)
{
    double scale=1;
    for (int n=0; n<12; n++,scale*=0.5) {
        RequestResult r=posture_controller_sample(state,config,now_us,scale,out);
        if (r.code!=LOCO_RATE_LIMIT) return r;
    }
    return result(LOCO_RATE_LIMIT);
}

void posture_controller_hold(PostureController *state)
{
    if (!state) return;
    state->active=0; memset(state->velocity,0,sizeof(state->velocity));
}
