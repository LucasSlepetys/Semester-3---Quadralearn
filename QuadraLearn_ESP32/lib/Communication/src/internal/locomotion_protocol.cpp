/*
 * Production adapter shared by the PC and Raspberry Pi.
 * Validate command parameters, call the public C API and encode its result.
 * Motion rules stay in Locomotion; no sensor reads, gait updates or PWM calls here.
 * Enum names are explicit wire strings; consumers do not depend on enum integers.
 */
#include "locomotion_protocol.h"
#include "protocol_reply.h"
#include <math.h>
#include <string.h>

static int same(const char *a, const char *b) { return a && strcmp(a,b)==0; }
static const char *safe_name(int value, const char *const *names, int count)
{ return value>=0 && value<count ? names[value] : "UNKNOWN"; }
const char *locomotion_protocol_code_name(LocoCode code)
{
    static const char *const names[] = {
        "LOCO_OK","LOCO_ALREADY_ACTIVE","LOCO_ALREADY_STOPPING","LOCO_ALREADY_STOPPED",
        "LOCO_ALREADY_DISABLED","LOCO_INVALID_ARGUMENT","LOCO_NOT_INITIALIZED",
        "LOCO_INVALID_CONFIGURATION","LOCO_NOT_ALLOWED","LOCO_UNSUPPORTED_GAIT","LOCO_NOT_READY",
        "LOCO_NOT_PREPARED","LOCO_NOT_ON_FLOOR","LOCO_POSTURE_BUSY","LOCO_STOPPING","LOCO_PWM_NOT_READY",
        "LOCO_BLOCKING_FAULT","LOCO_FEEDBACK_INVALID","LOCO_FEEDBACK_STALE","LOCO_IMU_INVALID",
        "LOCO_IMU_STALE","LOCO_UNREACHABLE_TARGET","LOCO_JOINT_LIMIT","LOCO_RATE_LIMIT",
        "LOCO_OUTPUT_ERROR","LOCO_TIMING_ERROR","LOCO_CONTROL_LINK_LOST","LOCO_STAGE_UNAVAILABLE",
        "LOCO_SUPPORT_GEOMETRY","LOCO_SUPPORT_MARGIN","LOCO_SHIFT_LIMIT","LOCO_TRIAL_BUSY",
        "LOCO_TROT_TILT","LOCO_TROT_TRACKING","LOCO_TROT_DURATION"
    };
    static_assert(sizeof(names)/sizeof(names[0])==LOCO_CODE_COUNT,"Update wire code names");
    return safe_name(code,names,LOCO_CODE_COUNT);
}
static void number(cJSON *o, const char *key, double value)
{ cJSON_AddItemToObject(o,key,isfinite(value) ? cJSON_CreateNumber(value) : cJSON_CreateNull()); }
static int numeric(const cJSON *p, const char *key, double *out)
{
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(p,key);
    if (!cJSON_IsNumber(v) || !isfinite(v->valuedouble)) return 0;
    *out = v->valuedouble; return 1;
}

//The router has already checked the envelope and duplicate parameter names.
const char *locomotion_protocol_handle(const char *command, const cJSON *params,
                                      const RequestContext *request, RequestResult *out,
                                      int *include_status)
{
    *include_status = 0;
    int n = cJSON_GetArraySize(params);
    if (same(command,"set_posture")) {
        PostureCommand p;
        if (n!=3 || !numeric(params,"height_m",&p.height_m) || !numeric(params,"roll_rad",&p.roll_rad)
            || !numeric(params,"pitch_rad",&p.pitch_rad)) return "COMM_BAD_PARAMS";
        *out = locomotion_set_posture(request,&p);
    } else if (same(command,"set_motion")) {
        MotionCommand m;
        if (n!=2 || !numeric(params,"forward_m_s",&m.forward_m_s)
            || !numeric(params,"yaw_rate_rad_s",&m.yaw_rate_rad_s)) return "COMM_BAD_PARAMS";
        *out = locomotion_set_motion(request,&m);
    } else if (same(command,"select_gait")) {
        const char *g = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(params,"gait"));
        if (n!=1 || (!same(g,"crawl") && !same(g,"trot"))) return "COMM_BAD_PARAMS";
        *out = locomotion_select_gait(request,same(g,"crawl") ? GAIT_CRAWL : GAIT_TROT);
    } else {
        if (n!=0) return "COMM_BAD_PARAMS";
        if (same(command,"prepare")) *out = locomotion_prepare(request);
        else if (same(command,"confirm_on_floor")) *out = locomotion_confirm_on_floor(request);
        else if (same(command,"disable_pwm")) *out = locomotion_disable_pwm(request);
        else if (same(command,"start")) *out = locomotion_start(request);
        else if (same(command,"stop")) *out = locomotion_stop(request);
        else if (same(command,"get_status")) {
            memset(out,0,sizeof(*out)); out->request_id = request->request_id;
            out->accepted = true; out->code = LOCO_OK; out->leg = LEG_NONE; out->joint = JOINT_NONE;
            *include_status = 1;
        } else return "COMM_UNKNOWN_COMMAND";
    }
    return NULL;
}

static void write_operation(cJSON *parent, const char *key, const OperationRecord *op)
{
    static const char *const results[] = {"OP_NONE","OP_IN_PROGRESS","OP_COMPLETED","OP_FAILED","OP_INTERRUPTED","OP_SUPERSEDED"};
    static const char *const stages[] = {"STAGE_NONE","STAGE_STORED","STAGE_INITIAL_HOLD","STAGE_MOVING_TO_STAND",
        "STAGE_ADJUSTING_POSTURE","STAGE_LANDING","STAGE_RETURNING_FEET","STAGE_DISABLING_PWM","STAGE_FINISHED"};
    cJSON *o = cJSON_AddObjectToObject(parent,key);
    cJSON_AddStringToObject(o,"result",safe_name(op->result,results,6));
    if (op->result==OP_NONE) return;
    number(o,"request_id",op->request_id);
    cJSON_AddStringToObject(o,"stage",safe_name(op->stage,stages,9));
    cJSON_AddStringToObject(o,"code",locomotion_protocol_code_name(op->code));
}
//Wire strings are stable; enum integers stay private to C/C++ callers.
static const char *quality_name(MeasurementQuality quality)
{
    static const char *const names[]={"UNAVAILABLE","VALID","READ_ERROR","CONVERSION_ERROR","INVALID_VALUE"};
    return safe_name(quality,names,5);
}
static void angle(cJSON *o, const char *key, double value)
{ number(o,key,isfinite(value) ? round(value*1e6)/1e6 : value); }
static void measurement(cJSON *o, const char *key, const AngleMeasurement *m)
{
    cJSON *item=cJSON_AddObjectToObject(o,key);
    angle(item,"value_rad",m->value_rad);
    cJSON_AddStringToObject(item,"quality",quality_name(m->quality));
    number(item,"sampled_at_us",(double)m->sampled_at_us);
}
static void pair(cJSON *o, const char *key, const double values[2])
{
    cJSON *a=cJSON_AddArrayToObject(o,key);
    for (int k=0; k<2; k++) cJSON_AddItemToArray(a,isfinite(values[k])
        ? cJSON_CreateNumber(round(values[k]*1e6)/1e6) : cJSON_CreateNull());
}
static void write_imu_problem(cJSON *o, const ImuProblemDetails *d)
{
    if (d->cause==IMU_CAUSE_NONE) return;
    static const char *const streams[]={"NONE","roll","pitch","gyro","reference"};
    static const char *const causes[]={"NONE","UNAVAILABLE","INVALID","NONFINITE","FUTURE_TIME",
        "STALE","REFERENCE_CHANGED","EULER_SINGULARITY"};
    cJSON *item=cJSON_AddObjectToObject(o,"imu");
    cJSON_AddStringToObject(item,"stream",safe_name(d->stream,streams,5));
    cJSON_AddStringToObject(item,"cause",safe_name(d->cause,causes,8));
    cJSON_AddStringToObject(item,"quality",quality_name(d->quality));
    number(item,"sampled_at_us",(double)d->sampled_at_us);
    number(item,"maximum_age_us",(double)d->maximum_age_us);
    number(item,"reference_epoch",d->reference_epoch); number(item,"expected_epoch",d->expected_epoch);
}
static void write_attitude(cJSON *o, const AttitudeCorrectionStatus *a)
{
    cJSON *item=cJSON_AddObjectToObject(o,"attitude");
    cJSON_AddBoolToObject(item,"enabled",a->enabled); cJSON_AddBoolToObject(item,"active",a->active);
    cJSON_AddBoolToObject(item,"limited",a->limited); cJSON_AddBoolToObject(item,"recovery_required",a->recovery_required);
    cJSON *ref=cJSON_AddObjectToObject(item,"reference_posture");
    angle(ref,"height_m",a->reference_posture.height_m); angle(ref,"roll_rad",a->reference_posture.roll_rad);
    angle(ref,"pitch_rad",a->reference_posture.pitch_rad);
    measurement(item,"measured_roll",&a->measured_roll); measurement(item,"measured_pitch",&a->measured_pitch);
    cJSON_AddStringToObject(item,"gyro_quality",quality_name(a->gyro_quality));
    number(item,"gyro_sampled_at_us",(double)a->gyro_sampled_at_us); number(item,"reference_epoch",a->reference_epoch);
    pair(item,"correction_rad",a->correction_rad); pair(item,"p_rad",a->p_rad);
    pair(item,"d_rad",a->d_rad); pair(item,"i_rad",a->i_rad);
    cJSON *flags=cJSON_AddArrayToObject(item,"limit_flags");
    for (int k=0; k<2; k++) cJSON_AddItemToArray(flags,cJSON_CreateNumber(a->limit_flags[k]));
}

static void vector(cJSON *o,const char *key,const double *values,int n)
{
    cJSON *a=cJSON_AddArrayToObject(o,key);
    for(int k=0;k<n;k++) cJSON_AddItemToArray(a,isfinite(values[k])
        ? cJSON_CreateNumber(round(values[k]*1e6)/1e6) : cJSON_CreateNull());
}
static void write_crawl(cJSON *o,const CrawlStatus *s)
{
    static const char *const phases[]={"IDLE","CHECKING","TRANSFER","SHIFT_HOLD","LIFT","MOVE",
        "LOWER","BOUNDARY","RETURN_BODY","COMPLETE","PAUSED"};
    cJSON *v=cJSON_AddObjectToObject(o,"crawl");
    cJSON_AddBoolToObject(v,"valid",s->valid);
    cJSON_AddStringToObject(v,"phase",safe_name(s->phase,phases,11));
    cJSON_AddBoolToObject(v,"returning_nominal",s->returning_nominal);
    cJSON_AddBoolToObject(v,"all_feet_down",s->all_feet_down);
    number(v,"swing_leg",s->swing_leg);number(v,"cycle_count",s->cycle_count);number(v,"step_count",s->step_count);
    vector(v,"reference_xy_W_m",s->reference_xy_W_m,2);vector(v,"body_origin_W_m",s->body_origin_W_m,3);
    vector(v,"support_shift_W_m",s->support_shift_W_m,2);vector(v,"estimated_com_W_m",s->estimated_com_W_m,3);
    angle(v,"heading_rad",s->heading_rad);angle(v,"predicted_margin_m",s->predicted_margin_m);
    angle(v,"joint_headroom_rad",s->joint_headroom_rad);
    cJSON *feet=cJSON_AddObjectToObject(v,"feet_W_m");
    static const char *const legs[]={"FL","FR","RL","RR"};
    for(int l=0;l<4;l++) vector(feet,legs[l],s->foot_bottom_W_m[l],3);
}

static void write_problem(cJSON *o, LocoCode code, const ProblemStatus *p)
{
    static const char *const responses[] = {"RESPONSE_NONE","RESPONSE_CONTINUING","RESPONSE_LANDING_TO_HOLD","RESPONSE_HOLDING_TARGETS"};
    cJSON_AddStringToObject(o,"code",locomotion_protocol_code_name(code));
    cJSON_AddStringToObject(o,"severity",p->severity==SEVERITY_FAULT ? "FAULT" : "WARNING");
    cJSON_AddStringToObject(o,"response",safe_name(p->response,responses,4));
    cJSON_AddBoolToObject(o,"operator_required",p->operator_required);
    write_imu_problem(o,&p->imu);
    cJSON *legs = cJSON_AddArrayToObject(o,"affected_leg");
    cJSON *joints = cJSON_AddArrayToObject(o,"affected_joint");
    for (int l=0; l<LEG_COUNT; l++) {
        if (p->affected_leg[l]) cJSON_AddItemToArray(legs,cJSON_CreateNumber(l));
        for (int j=0; j<JOINT_COUNT; j++) if (p->affected_joint[l][j]) {
            cJSON *pair = cJSON_CreateArray(); cJSON_AddItemToArray(joints,pair);
            cJSON_AddItemToArray(pair,cJSON_CreateNumber(l)); cJSON_AddItemToArray(pair,cJSON_CreateNumber(j));
        }
    }
}

//Copy the published status; do not advance locomotion while serializing it.
cJSON *locomotion_protocol_write_status(void)
{
    static LocomotionStatus s;
    locomotion_get_status(&s);
    static const char *const states[] = {"STATE_DISABLED","STATE_PREPARING","STATE_WAITING_FOR_FLOOR","STATE_STANDING",
        "STATE_WALKING","STATE_PAUSING","STATE_STOPPING","STATE_FAULT_STOPPING","STATE_FAULT_HOLD","STATE_DISABLING_PWM","STATE_SUPPORT_TEST"};
    static const char *const pwm[] = {"PWM_UNKNOWN","PWM_DISABLED","PWM_ENABLING","PWM_ENABLED","PWM_DISABLING","PWM_PARTIAL"};
    static const char *const commands[] = {"set_posture","select_gait","set_motion","prepare","confirm_on_floor","start","stop","disable_pwm"};
    cJSON *o = cJSON_CreateObject();
    number(o,"boot_id",s.boot_id); number(o,"update_seq",(double)s.update_seq); number(o,"timestamp_us",(double)s.timestamp_us);
    cJSON_AddStringToObject(o,"state",safe_name(s.state,states,11));
    cJSON_AddStringToObject(o,"pwm_state",safe_name(s.pwm_state,pwm,6));
    cJSON_AddBoolToObject(o,"prepared",s.prepared); cJSON_AddBoolToObject(o,"floor_confirmed",s.floor_confirmed);
    cJSON_AddBoolToObject(o,"start_active",s.start_active); cJSON_AddBoolToObject(o,"ready_for_start",s.ready_for_start);
    cJSON *reasons = cJSON_AddArrayToObject(o,"readiness_reason");
    for (int c=0; c<LOCO_CODE_COUNT; c++) if (s.readiness_reason[c])
        cJSON_AddItemToArray(reasons,cJSON_CreateString(locomotion_protocol_code_name((LocoCode)c)));
    cJSON *posture = cJSON_AddObjectToObject(o,"requested_posture");
    number(posture,"height_m",s.requested_posture.height_m); number(posture,"roll_rad",s.requested_posture.roll_rad);
    number(posture,"pitch_rad",s.requested_posture.pitch_rad);
    cJSON_AddBoolToObject(o,"planned_posture_valid",s.planned_posture_valid);
    cJSON *planned = cJSON_AddObjectToObject(o,"planned_posture");
    number(planned,"height_m",s.planned_posture.height_m);
    number(planned,"roll_rad",s.planned_posture.roll_rad);
    number(planned,"pitch_rad",s.planned_posture.pitch_rad);
    write_attitude(o,&s.attitude);
    write_crawl(o,&s.crawl);
    if (s.gait==GAIT_TROT) {
        cJSON *t=cJSON_AddObjectToObject(o,"trot");
        number(t,"slowed",s.trot_slow_frames);
        number(t,"waits",s.trot_wait_frames);
        number(t,"loop_us",s.trot_peak_loop_us);
        number(t,"math_us",s.trot_peak_math_us);
    }
    cJSON_AddStringToObject(o,"gait",s.gait==GAIT_TROT ? "trot" : "crawl");
    cJSON *requested = cJSON_AddObjectToObject(o,"requested_motion"), *applied = cJSON_AddObjectToObject(o,"applied_motion");
    number(requested,"forward_m_s",s.requested_motion.forward_m_s); number(requested,"yaw_rate_rad_s",s.requested_motion.yaw_rate_rad_s);
    number(applied,"forward_m_s",s.applied_motion.forward_m_s); number(applied,"yaw_rate_rad_s",s.applied_motion.yaw_rate_rad_s);
    cJSON_AddBoolToObject(o,"motion_request_valid",s.motion_request_valid); number(o,"motion_request_id",s.motion_request_id);
    cJSON *progress = cJSON_AddObjectToObject(o,"command");
    for (int c=0; c<CMD_COUNT; c++) {
        cJSON *item = cJSON_AddObjectToObject(progress,commands[c]);
        write_operation(item,"latest",&s.command[c].latest); write_operation(item,"last_finished",&s.command[c].last_finished);
    }
    cJSON *legs = cJSON_AddArrayToObject(o,"leg");
    for (int l=0; l<LEG_COUNT; l++) {
        cJSON *item = cJSON_CreateObject(); cJSON_AddItemToArray(legs,item);
        cJSON_AddBoolToObject(item,"valid",s.leg[l].valid);
        cJSON_AddStringToObject(item,"phase",s.leg[l].phase==PHASE_SWING ? "SWING" : "STANCE");
        cJSON_AddBoolToObject(item,"lift_off",s.leg[l].lift_off); cJSON_AddBoolToObject(item,"touchdown",s.leg[l].touchdown);
        number(item,"transition_count",s.leg[l].transition_count);
    }
    cJSON *problems = cJSON_AddArrayToObject(o,"problem");
    for (int c=0; c<LOCO_CODE_COUNT; c++) if (s.problem[c].active) {
        cJSON *item = cJSON_CreateObject(); cJSON_AddItemToArray(problems,item); write_problem(item,(LocoCode)c,&s.problem[c]);
    }
    cJSON *last = cJSON_AddObjectToObject(o,"last_fault");
    cJSON_AddBoolToObject(last,"valid",s.last_fault.valid);
    if (s.last_fault.valid) {
        number(last,"occurred_at_us",(double)s.last_fault.occurred_at_us);
        write_problem(last,s.last_fault.code,&s.last_fault.details);
    }
    return o;
}

cJSON *locomotion_protocol_write_reply(const RequestResult *r, int include_status)
{
    cJSON *o = protocol_reply_create(1,r->request_id,"locomotion",r->accepted,locomotion_protocol_code_name(r->code));
    if (!o) return NULL;
    if (r->leg!=LEG_NONE || r->joint!=JOINT_NONE || r->has_angle_details) {
        cJSON *d = cJSON_AddObjectToObject(o,"details");
        number(d,"leg",r->leg); number(d,"joint",r->joint);
        cJSON_AddBoolToObject(d,"has_angle_details",r->has_angle_details);
        if (r->has_angle_details) {
            number(d,"angle_rad",r->angle_rad); number(d,"minimum_rad",r->minimum_rad); number(d,"maximum_rad",r->maximum_rad);
        }
    }
    if (include_status) cJSON_AddItemToObject(o,"status",locomotion_protocol_write_status());
    return o;
}
