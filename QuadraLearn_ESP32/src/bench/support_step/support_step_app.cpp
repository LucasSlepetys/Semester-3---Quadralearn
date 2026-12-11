/*
 * Test-only JSON routes for one support-shift attempt.
 * Reuses the production parser, heartbeat and normal posture commands.
 * Calls shared Locomotion; never reads sensors or sends PWM itself.
 * Settings are RAM-only. Export observations before changing permanent defaults.
 */
#include "support_step_app.h"
#include "support_step_settings.h"
#include "request_router.h"
#include "internal/locomotion_protocol.h"
#include <math.h>
#include <string.h>

static const char *const legs[]={"FL","FR","RL","RR"};
static const char *const modes[]={"shift_only","lift_only","small_step"};
static const char *const phases[]={"IDLE","CHECKING","SHIFT","SHIFT_HOLD","LIFT","RAISED_HOLD","FORWARD","LOWER","COMPLETE","PAUSED"};
static const char *const results[]={"NONE","IN_PROGRESS","COMPLETED","FAILED","INTERRUPTED","SUPERSEDED"};
static int same(const char *a,const char *b) { return a && strcmp(a,b)==0; }
static void number(cJSON *o,const char *key,double v)
{ cJSON_AddItemToObject(o,key,isfinite(v) ? cJSON_CreateNumber(round(v*1e6)/1e6) : cJSON_CreateNull()); }
static void vector(cJSON *o,const char *key,const double *v,int n)
{
    cJSON *a=cJSON_AddArrayToObject(o,key);
    for(int k=0;k<n;k++) cJSON_AddItemToArray(a,isfinite(v[k]) ? cJSON_CreateNumber(round(v[k]*1e6)/1e6) : cJSON_CreateNull());
}
static void settings_json(cJSON *o,const SupportTrialStatus *s)
{
    const SupportShiftSettings *v=&s->settings;
    const double values[]={v->margin_m,0,0,v->maximum_shift_m,v->shift_speed_m_s,v->swing_lift_m,
        v->step_forward_m,v->foot_speed_m_s,v->com_allowance_m,v->correction_reserve_rad,
        v->minimum_motion_s,v->shift_hold_s,s->timing.raised_hold_s};
    cJSON *a=cJSON_AddObjectToObject(o,"settings");
    for(unsigned k=0;k<sizeof(values)/sizeof(*values);k++) if(k!=1 && k!=2)
        number(a,SUPPORT_TUNE_BOUNDS[k].name,values[k]);
    vector(a,"trim_forward_m",v->trim_forward_m,4);vector(a,"trim_left_m",v->trim_left_m,4);
}
static void write_status(cJSON *parent)
{
    SupportTrialStatus s;locomotion_trial_get_status(&s);
    cJSON *o=cJSON_AddObjectToObject(parent,"support_step");
    cJSON_AddBoolToObject(o,"busy",s.busy);cJSON_AddBoolToObject(o,"paused",s.paused);
    cJSON_AddBoolToObject(o,"preview_only",s.preview_only);cJSON_AddBoolToObject(o,"all_feet_down",s.all_feet_down);
    cJSON_AddStringToObject(o,"leg",legs[s.leg]);cJSON_AddStringToObject(o,"mode",modes[s.mode]);
    cJSON_AddStringToObject(o,"phase",phases[s.phase]);cJSON_AddStringToObject(o,"result",results[s.result]);
    number(o,"request_id",s.request_id);number(o,"checked_samples",s.checked_samples);number(o,"total_samples",s.total_samples);
    cJSON_AddStringToObject(o,"code",locomotion_protocol_code_name(s.last_result.code));
    number(o,"failed_leg",s.last_result.leg);number(o,"failed_joint",s.last_result.joint);
    cJSON_AddBoolToObject(o,"has_angle_details",s.last_result.has_angle_details);
    number(o,"angle_rad",s.last_result.angle_rad);number(o,"minimum_rad",s.last_result.minimum_rad);number(o,"maximum_rad",s.last_result.maximum_rad);
    vector(o,"body_origin_W_m",s.body_origin_W_m,3);vector(o,"estimated_com_W_m",s.estimated_com_W_m,3);
    vector(o,"automatic_shift_W_m",s.automatic_shift_W_m,2);vector(o,"target_body_xy_W_m",s.target_body_xy_W_m,2);
    cJSON *feet=cJSON_AddObjectToObject(o,"feet_W_m");
    for(int l=0;l<4;l++) vector(feet,legs[l],s.foot_bottom_W_m[l],3);
    number(o,"predicted_margin_m",s.predicted_margin_m);number(o,"headroom_rad",s.preview_min_joint_headroom_rad);
    number(o,"duration_s",s.planned_duration_s);
}
static void write_info(cJSON *o)
{
    SupportTrialStatus s;locomotion_trial_get_status(&s);
    settings_json(o,&s);
    cJSON *bounds=cJSON_AddObjectToObject(o,"support_tuning_bounds");
    for(unsigned k=0;k<sizeof(SUPPORT_TUNE_BOUNDS)/sizeof(*SUPPORT_TUNE_BOUNDS);k++) {
        const SupportTuneBound *b=&SUPPORT_TUNE_BOUNDS[k];double v[]={b->minimum,b->maximum};vector(bounds,b->name,v,2);
    }
    number(o,"support_preview_intervals",s.timing.preview_intervals);
}
static int index(const cJSON *p,const char *key,const char *const *names,int n)
{
    const char *v=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(p,key));
    for(int k=0;k<n;k++) if(same(v,names[k])) return k;
    return -1;
}
static cJSON *handle(const char *module,const char *command,const cJSON *params,uint32_t id,uint64_t now,bool healthy)
{
    if (!same(module,"support_step")) return NULL;
    RequestContext request={id,now};RequestResult r={};r.request_id=id;r.leg=LEG_NONE;r.joint=JOINT_NONE;
    r.code=LOCO_INVALID_ARGUMENT;int n=cJSON_GetArraySize(params),include_settings=0;
    if (same(command,"get_settings") && n==0) { r.accepted=true;r.code=LOCO_OK;include_settings=1; }
    else if (!healthy) r.code=LOCO_CONTROL_LINK_LOST;
    else if (same(command,"apply_settings")) {
        int leg=index(params,"leg",legs,4);
        SupportTrialStatus s;locomotion_trial_get_status(&s);SupportShiftSettings *v=&s.settings;
        double *fields[]={&v->margin_m,NULL,NULL,&v->maximum_shift_m,&v->shift_speed_m_s,&v->swing_lift_m,
            &v->step_forward_m,&v->foot_speed_m_s,&v->com_allowance_m,&v->correction_reserve_rad,
            &v->minimum_motion_s,&v->shift_hold_s,&s.timing.raised_hold_s};
        unsigned count=sizeof(fields)/sizeof(*fields);int valid=leg>=0 && n==(int)count+1;
        if (leg>=0) { fields[1]=&v->trim_forward_m[leg];fields[2]=&v->trim_left_m[leg]; }
        for(unsigned k=0;valid && k<count;k++) {
            const SupportTuneBound *b=&SUPPORT_TUNE_BOUNDS[k];const cJSON *x=cJSON_GetObjectItemCaseSensitive(params,b->name);
            valid=cJSON_IsNumber(x) && isfinite(x->valuedouble) && x->valuedouble>=b->minimum-1e-12 && x->valuedouble<=b->maximum+1e-12;
            if(valid) *fields[k]=x->valuedouble;
        }
        if(valid) { r=locomotion_trial_set_settings(&request,v,&s.timing);include_settings=r.accepted; }
    } else if (same(command,"preview") || same(command,"run")) {
        int leg=index(params,"leg",legs,4),mode=index(params,"mode",modes,3);
        if(n==2 && leg>=0 && mode>=0) r=locomotion_trial_begin(&request,(LegId)leg,(SupportStepMode)mode,same(command,"run"));
    } else if (same(command,"stop") && n==0) r=locomotion_trial_stop(&request);
    else if (same(command,"recover_land") && n==0) r=locomotion_trial_recover_land(&request);
    cJSON *o=locomotion_protocol_write_reply(&r,0);
    cJSON_ReplaceItemInObjectCaseSensitive(o,"module",cJSON_CreateString("support_step"));
    if(include_settings) { SupportTrialStatus s;locomotion_trial_get_status(&s);settings_json(o,&s); }
    return o;
}
static const RequestRouterExtension extension={"support_step",handle,write_status,write_info};

//Register trial actions on the same UART owner; no service or main-loop duplicate.
void support_step_app_initialize(LocomotionConfig *settings)
{
    locomotion_trial_initialize(settings,&SUPPORT_STEP_TIMING);
    request_router_set_extension(&extension);
}
