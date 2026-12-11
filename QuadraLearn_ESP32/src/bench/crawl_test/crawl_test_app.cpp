/*
 * Finite crawl experiment using the production motion, Start and Stop functions.
 * A cycle/time limit sends zero motion, lands and holds the reached footprint.
 * Only an explicit operator Stop returns the feet to nominal stance.
 * Faults disarm this test; it never restarts or disables PWM automatically.
 */
#include "crawl_test_app.h"
#include "crawl_test_settings.h"
#include "locomotion.h"
#include "request_router.h"
#include "internal/locomotion_protocol.h"
#include <math.h>
#include <string.h>

static bool armed, returning, landing, limit_reached;
static unsigned cycles, first_cycle, first_step, completed_steps;
static double seconds;
static uint32_t request_id, stop_request_id;
static uint64_t started_at_us, elapsed_us;
static const char *result="NONE";
static bool same(const char *a,const char *b) { return a && strcmp(a,b)==0; }
static bool zero(const MotionCommand *m) { return m->forward_m_s==0 && m->yaw_rate_rad_s==0; }
static void write_info(cJSON *info)
{
    cJSON *o=cJSON_AddObjectToObject(info,"crawl_test_settings");
    cJSON_AddNumberToObject(o,"default_cycles",CRAWL_TEST_DEFAULT_CYCLES);
    cJSON_AddNumberToObject(o,"max_cycles",CRAWL_TEST_MAX_CYCLES);
    cJSON_AddNumberToObject(o,"max_duration_s",CRAWL_TEST_MAX_DURATION_S);
    cJSON_AddStringToObject(o,"finish_action","ZERO_AND_HOLD");
}
static void write_status(cJSON *parent)
{
    cJSON *o=cJSON_AddObjectToObject(parent,"crawl_test");
    cJSON_AddBoolToObject(o,"armed",armed);cJSON_AddBoolToObject(o,"returning",returning);
    cJSON_AddBoolToObject(o,"landing",landing);
    cJSON_AddStringToObject(o,"result",result);cJSON_AddNumberToObject(o,"request_id",request_id);
    cJSON_AddNumberToObject(o,"cycles",cycles);cJSON_AddNumberToObject(o,"first_cycle",first_cycle);
    cJSON_AddNumberToObject(o,"first_step",first_step);cJSON_AddNumberToObject(o,"completed_steps",completed_steps);
    cJSON_AddNumberToObject(o,"duration_s",seconds);cJSON_AddNumberToObject(o,"elapsed_s",elapsed_us*1e-6);
}
static cJSON *handle(const char *module,const char *command,const cJSON *params,uint32_t id,uint64_t now,bool healthy)
{
    if(!same(module,"crawl_test")) return NULL;
    RequestContext request={id,now};RequestResult r={};r.request_id=id;r.leg=LEG_NONE;r.joint=JOINT_NONE;r.code=LOCO_INVALID_ARGUMENT;
    const cJSON *n=cJSON_GetObjectItemCaseSensitive(params,"cycles"),*t=cJSON_GetObjectItemCaseSensitive(params,"duration_s");
    const cJSON *v=cJSON_GetObjectItemCaseSensitive(params,"forward_m_s"),*w=cJSON_GetObjectItemCaseSensitive(params,"yaw_rate_rad_s");
    static LocomotionStatus s;locomotion_get_status(&s);
    //Run supplies motion atomically; two-field requests may reuse a stored pair.
    int count=cJSON_GetArraySize(params);
    bool supplied=count==4 && cJSON_IsNumber(v) && cJSON_IsNumber(w);
    bool valid_motion=supplied || (count==2 && !v && !w);
    if(!healthy) r.code=LOCO_CONTROL_LINK_LOST;
    else if(armed || returning || landing || s.state!=STATE_STANDING || !s.crawl.all_feet_down
        || !s.ready_for_start || (s.start_active && !zero(&s.requested_motion))) r.code=LOCO_NOT_ALLOWED;
    else if(same(command,"run") && valid_motion && cJSON_IsNumber(n) && cJSON_IsNumber(t)
        && isfinite(n->valuedouble) && floor(n->valuedouble)==n->valuedouble
        && n->valuedouble>=0 && n->valuedouble<=CRAWL_TEST_MAX_CYCLES
        && isfinite(t->valuedouble) && t->valuedouble>=0 && t->valuedouble<=CRAWL_TEST_MAX_DURATION_S
        && (n->valuedouble>0 || t->valuedouble>0)) {
        MotionCommand motion=s.requested_motion;
        if(supplied) motion={v->valuedouble,w->valuedouble};
        if(!zero(&motion)) {
            r=locomotion_set_motion(&request,&motion);
            if(r.accepted) {
                r=locomotion_start(&request);
                if(!r.accepted) locomotion_set_motion(&request,&s.requested_motion);
            }
        }
        if(r.accepted) {
            r.code=LOCO_OK; //A fresh limited attempt may reuse an already-active Start.
            cycles=(unsigned)n->valuedouble;seconds=t->valuedouble;first_cycle=s.crawl.cycle_count;
            first_step=s.crawl.step_count;completed_steps=0;
            started_at_us=now;elapsed_us=0;request_id=id;armed=true;
            returning=landing=limit_reached=false;result="RUNNING";
        }
    }
    cJSON *o=locomotion_protocol_write_reply(&r,0);
    cJSON_ReplaceItemInObjectCaseSensitive(o,"module",cJSON_CreateString("crawl_test"));return o;
}
void crawl_test_app_initialize(void)
{
    armed=returning=landing=limit_reached=false;result="NONE";
    cycles=first_cycle=first_step=completed_steps=0;seconds=0;
    request_id=stop_request_id=0;started_at_us=elapsed_us=0;
    static const RequestRouterExtension extension={"crawl_test",handle,write_status,write_info};
    request_router_set_extension(&extension);
}
void crawl_test_app_update(uint64_t now,bool healthy)
{
    if(!armed && !returning && !landing) return;
    static LocomotionStatus s;locomotion_get_status(&s);elapsed_us=now>=started_at_us ? now-started_at_us : 0;
    completed_steps=s.crawl.step_count-first_step;
    if(!healthy || s.state==STATE_FAULT_HOLD || s.state==STATE_FAULT_STOPPING || !s.floor_confirmed) {
        armed=returning=landing=false;result="INTERRUPTED";return;
    }
    //Operator Stop owns nominal restoration; zero must never trigger that sequence.
    if(s.state==STATE_STOPPING) {
        armed=landing=false;returning=true;stop_request_id=s.command[CMD_STOP].latest.request_id;
        result="RETURNING_NOMINAL";
    }
    if(returning) {
        const OperationRecord *op=&s.command[CMD_STOP].latest;
        if(op->request_id==stop_request_id && op->result==OP_COMPLETED) {returning=false;result="COMPLETED_NOMINAL";}
        else if(op->result==OP_FAILED || op->result==OP_INTERRUPTED) {returning=false;result="INTERRUPTED";}
        return;
    }
    //Operator zero wins even on the last touchdown of a cycle.
    if(armed && (zero(&s.requested_motion) || s.state==STATE_PAUSING)) {
        armed=false;landing=true;limit_reached=false;result="LANDING_TO_HOLD";
    }
    if(landing) {
        if(s.crawl.all_feet_down && s.state==STATE_STANDING) {
            landing=false;result=limit_reached ? "COMPLETED_HOLD" : "HELD_AFTER_ZERO";
        }
        return;
    }
    if(!s.start_active) {armed=false;result="INTERRUPTED";return;}
    if((cycles && completed_steps>=4*cycles) || (seconds>0 && elapsed_us*1e-6>=seconds)) {
        MotionCommand rest={0,0};RequestContext request={request_id,now};
        RequestResult r=locomotion_set_motion(&request,&rest);
        armed=false;landing=r.accepted;limit_reached=r.accepted;
        result=r.accepted ? "LANDING_TO_HOLD" : "ZERO_REJECTED";
    }
}
