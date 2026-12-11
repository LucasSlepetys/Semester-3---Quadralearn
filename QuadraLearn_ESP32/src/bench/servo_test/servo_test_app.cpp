/*
 * Bench-only coordinator: capture one joint or all twelve, then move one joint.
 * Feedback establishes the initial pose once; later readings are display-only.
 * JSON requests choose actions; the shared ServoOutput service owns PWM.
 * PC loss cancels remaining movement and holds. Only explicit Disable shuts down.
 */
#include "servo_test_app.h"
#include "servo_test_settings.h"
#include "servo_output.h"
#include "hardware_settings.h"
#include "communication.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "cJSON.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

enum BenchState { DISABLED, ENABLING, HOLDING, MOVING, DISABLING, OUTPUT_FAULT };
static const double RAD_TO_DEG=180.0/3.14159265358979323846;
static ServoConfiguration installed;
static BenchState state;
static int whole_robot, move_leg, move_joint, pc_seen, pc_paused;
static double destination_q;
static uint32_t sequence, session, control_epoch;
static uint64_t last_pc_us, last_move_us, last_status_us;
static uint64_t last_loop_us, max_loop_gap_us;
static char last_error[240];
static int reply_pending, reply_id, reply_accepted, reply_light;
static char reply_code[80];
static ServoOutputResult reply_detail;

static uint64_t clock_us(void) { return (uint64_t)esp_timer_get_time(); }
static int same(const char *a,const char *b) { return a && strcmp(a,b)==0; }
static const char *field(const cJSON *o,const char *key)
{ return cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o,key)); }
static const char *state_name(void)
{
    switch(state) {
        case ENABLING:return "ENABLING"; case HOLDING:return "HOLDING";
        case MOVING:return "MOVING"; case DISABLING:return "DISABLING";
        case OUTPUT_FAULT:return "OUTPUT_FAULT"; default:return "DISABLED";
    }
}
static const char *code_name(ServoOutputCode code)
{
    switch(code) {
        case OUTPUT_OK:return "ACCEPTED"; case OUTPUT_NOT_READY:return "NOT_READY";
        case OUTPUT_BUSY:return "BUSY"; case OUTPUT_BAD_REQUEST:return "BAD_REQUEST";
        case OUTPUT_NOT_DISABLED:return "NOT_DISABLED"; case OUTPUT_NOT_ENABLED:return "NOT_ENABLED";
        case OUTPUT_BAD_CONFIGURATION:return "BAD_CONFIGURATION";
        case OUTPUT_OUTSIDE_LIMITS:return "OUTSIDE_CLEARED_LIMITS";
        case OUTPUT_OUTSIDE_TABLE:return "OUTSIDE_PWM_TABLE";
        default:return "PWM_HARDWARE_ERROR";
    }
}
static const char *channel_name(PwmChannelState channel)
{ return channel==CHANNEL_ENABLED ? "ENABLED" : channel==CHANNEL_DISABLED ? "DISABLED" : "UNKNOWN"; }
static void number(cJSON *o,const char *key,double value)
{ cJSON_AddItemToObject(o,key,isfinite(value) ? cJSON_CreateNumber(round(value*10000)/10000) : cJSON_CreateNull()); }
static int fresh(const AngleMeasurement *m,uint64_t now)
{ return m->quality==MEASUREMENT_VALID && isfinite(m->value_rad) && m->sampled_at_us<=now
      && now-m->sampled_at_us<=SERVO_TEST_FEEDBACK_MAX_AGE_US; }

static cJSON *status_body(uint64_t now, int light)
{
    cJSON *o=cJSON_CreateObject();
    cJSON_AddBoolToObject(o,"light",light);
    if (light) return o;
    ServoOutputReport output;
    JointFeedbackSnapshot feedback;
    FeedbackDiagnosticSnapshot diagnostic;
    servo_output_get_report(&output);
    servo_feedback_get_snapshot(&feedback);
    servo_feedback_get_diagnostics(&diagnostic);
    number(o,"session",session); number(o,"control_epoch",control_epoch);
    number(o,"now_us",(double)now);
    cJSON_AddStringToObject(o,"state",state_name());
    cJSON_AddStringToObject(o,"mode",whole_robot ? "whole_robot" : "single_joint");
    cJSON_AddBoolToObject(o,"pc_paused",pc_paused);
    cJSON_AddStringToObject(o,"last_error",last_error);
    number(o,"instruction_seq",output.instruction_seq);
    number(o,"max_loop_gap_us",(double)max_loop_gap_us);
    number(o,"move_leg",move_leg); number(o,"move_joint",move_joint);
    number(o,"destination_q_deg",state==MOVING ? destination_q*RAD_TO_DEG : NAN);
    cJSON *settings=cJSON_AddObjectToObject(o,"settings");
    number(settings,"step_deg",SERVO_TEST_STEP_DEG);
    number(settings,"max_step_deg",SERVO_TEST_MAX_STEP_DEG);
    number(settings,"speed_deg_s",SERVO_TEST_SPEED_DEG_S);
    number(settings,"move_period_us",(double)SERVO_TEST_MOVE_PERIOD_US);
    number(settings,"feedback_max_age_us",(double)SERVO_TEST_FEEDBACK_MAX_AGE_US);
    number(settings,"pc_timeout_us",(double)SERVO_TEST_PC_TIMEOUT_US);
    number(settings,"heartbeat_us",(double)SERVO_TEST_HEARTBEAT_US);
    number(settings,"status_us",(double)SERVO_TEST_STATUS_US);
    const ServoTemporaryOffsets *offset=&installed.joint[LEG_FL][JOINT_HIP_PITCH].temporary_offsets;
    cJSON *offsets=cJSON_AddObjectToObject(o,"s14_offsets");
    cJSON_AddNumberToObject(offsets,"feedback_V",offset->feedback_V);
    cJSON_AddNumberToObject(offsets,"pwm_us",offset->pwm_us);
    cJSON_AddBoolToObject(offsets,"editable",output.channel[LEG_FL][JOINT_HIP_PITCH]==CHANNEL_DISABLED
        && output.progress!=OUTPUT_IN_PROGRESS);
    cJSON *rows=cJSON_AddArrayToObject(o,"joints");
    for (int l=0;l<LEG_COUNT;l++) for (int j=0;j<JOINT_COUNT;j++) {
        cJSON *row=cJSON_CreateObject(); cJSON_AddItemToArray(rows,row);
        const FeedbackJointDiagnostic *d=&diagnostic.joint[l][j];
        const ServoAppliedTarget *c=&output.commanded[l][j];
        const ServoJointConfiguration *s=&installed.joint[l][j];
        number(row,"leg",l); number(row,"joint",j);
        cJSON_AddStringToObject(row,"servo_id",s->servo_id ? s->servo_id : "UNCONFIGURED");
        number(row,"pwm_gpio",ROBOT_SERVO_PWM_GPIO[l][j]);
        number(row,"feedback_gpio",ROBOT_FEEDBACK_SETTINGS.gpio[l][j]);
        cJSON_AddStringToObject(row,"channel",channel_name(output.channel[l][j]));
        cJSON_AddBoolToObject(row,"fresh",fresh(&feedback.joint[l][j],now));
        number(row,"voltage_V",d->voltage_quality==MEASUREMENT_VALID ? d->mean_voltage_V : NAN);
        number(row,"measured_a_deg",d->servo_angle_quality==MEASUREMENT_VALID ? d->servo_angle_deg : NAN);
        number(row,"measured_q_deg",feedback.joint[l][j].quality==MEASUREMENT_VALID ? feedback.joint[l][j].value_rad*RAD_TO_DEG : NAN);
        number(row,"min_q_deg",s->limits.available ? s->limits.joint_min_rad*RAD_TO_DEG : NAN);
        number(row,"max_q_deg",s->limits.available ? s->limits.joint_max_rad*RAD_TO_DEG : NAN);
        number(row,"command_q_deg",c->available ? c->q_rad*RAD_TO_DEG : NAN);
        number(row,"pulse_us",c->available ? c->pulse_us : NAN);
    }
    return o;
}

static void send_message(uint64_t now, int is_reply)
{
    cJSON *message=cJSON_CreateObject();
    cJSON_AddNumberToObject(message,"version",1);
    cJSON_AddStringToObject(message,"module","servo_test");
    cJSON_AddStringToObject(message,"type",is_reply ? "reply" : "status");
    if (is_reply) {
        number(message,"id",reply_id);
        cJSON_AddBoolToObject(message,"accepted",reply_accepted);
        cJSON_AddStringToObject(message,"code",reply_code);
        cJSON *detail=cJSON_AddObjectToObject(message,"detail");
        number(detail,"leg",reply_detail.leg); number(detail,"joint",reply_detail.joint);
        number(detail,"requested_q_deg",reply_detail.requested_q_rad*RAD_TO_DEG);
        number(detail,"min_q_deg",reply_detail.min_q_rad*RAD_TO_DEG);
        number(detail,"max_q_deg",reply_detail.max_q_rad*RAD_TO_DEG);
    }
    cJSON_AddItemToObject(message,"status",status_body(now,is_reply && reply_light));
    static char buffer[COMMUNICATION_TX_CAPACITY]; //Keep the large UART buffer off the loop stack.
    int ok=cJSON_PrintPreallocated(message,buffer,sizeof(buffer)-1,0);
    cJSON_Delete(message);
    if (ok && communication_queue_line(buffer)) {
        if (is_reply) reply_pending=0;
        if (!is_reply || !reply_light) last_status_us=now;
    }
}

static void explain_error(const char *code,const ServoOutputResult *r)
{
    const char *legs[]={"FL","FR","RL","RR"};
    const char *joints[]={"hip roll","hip pitch","knee pitch"};
    if (r->leg<0 || r->joint<0) snprintf(last_error,sizeof(last_error),"%s",code);
    else if (r->code==OUTPUT_OUTSIDE_LIMITS)
        snprintf(last_error,sizeof(last_error),"%s %s: requested %.2f deg; allowed %.2f to %.2f deg. %s",
            legs[r->leg],joints[r->joint],r->requested_q_rad*RAD_TO_DEG,
            r->min_q_rad*RAD_TO_DEG,r->max_q_rad*RAD_TO_DEG,code);
    else snprintf(last_error,sizeof(last_error),"%s %s: %s",legs[r->leg],joints[r->joint],code);
}

static void stop_remaining_move(void)
{
    servo_output_cancel_pending_enable();
    if (state==ENABLING) state=DISABLED;
    if (state==MOVING) state=HOLDING;
}

static int integer(const cJSON *o,const char *key,int low,int high,int *out)
{
    const cJSON *v=cJSON_GetObjectItemCaseSensitive(o,key);
    if (!cJSON_IsNumber(v) || !isfinite(v->valuedouble) || v->valuedouble<low
        || v->valuedouble>high || floor(v->valuedouble)!=v->valuedouble) return 0;
    *out=(int)v->valuedouble; return 1;
}
static int current_session(const cJSON *params)
{
    const cJSON *s=cJSON_GetObjectItemCaseSensitive(params,"session");
    const cJSON *e=cJSON_GetObjectItemCaseSensitive(params,"control_epoch");
    return cJSON_IsNumber(s) && cJSON_IsNumber(e) && s->valuedouble==session && e->valuedouble==control_epoch;
}

//Parse one complete request. Even if TX is busy, Hold/Disable takes effect now.
static void handle_line(const char *line,uint64_t now)
{
    cJSON *request=cJSON_Parse(line);
    const cJSON *version=cJSON_GetObjectItemCaseSensitive(request,"version");
    int id;
    if (!request || !same(field(request,"type"),"request") || !same(field(request,"module"),"servo_test")
        || !cJSON_IsNumber(version) || version->valuedouble!=1 || !integer(request,"id",1,2147483647,&id)) {
        cJSON_Delete(request); return;
    }
    const char *command=field(request,"command");
    const cJSON *params=cJSON_GetObjectItemCaseSensitive(request,"params");
    int urgent=same(command,"hold") || same(command,"disable_pwm");
    //One reply slot is sufficient for the normal single-request PC link.
    //An urgent request may replace an unsent old reply; its action is never queued behind it.
    if (reply_pending && !urgent) { cJSON_Delete(request); return; }
    pc_seen=1; last_pc_us=now;
    reply_id=id; reply_pending=1; reply_accepted=0; reply_light=0;
    reply_detail={}; reply_detail.leg=reply_detail.joint=-1;
    reply_detail.requested_q_rad=reply_detail.min_q_rad=reply_detail.max_q_rad=NAN;
    const char *code="BAD_REQUEST";
    ServoOutputInstruction in={}; in.instruction_seq=++sequence;
    if (same(command,"get_status") || same(command,"heartbeat")) {
        code="OK"; reply_accepted=1; reply_light=same(command,"heartbeat");
    } else if (same(command,"clear_error")) {
        last_error[0]=0; code="OK"; reply_accepted=1;
    } else if (same(command,"hold")) {
        stop_remaining_move(); code="HOLDING_CURRENT_COMMAND"; reply_accepted=1;
    } else if (same(command,"disable_pwm")) {
        stop_remaining_move(); in.action=OUTPUT_DISABLE_PWM;
        reply_detail=servo_output_submit(&in,now);
        if (reply_detail.code==OUTPUT_OK || state==DISABLING) {
            state=DISABLING; code="DISABLING_PWM"; reply_accepted=1;
        } else code=code_name(reply_detail.code);
    } else if (same(command,"set_s14_offsets")) {
        ServoOutputReport output; servo_output_get_report(&output);
        const cJSON *v=cJSON_GetObjectItemCaseSensitive(params,"feedback_V");
        const cJSON *p=cJSON_GetObjectItemCaseSensitive(params,"pwm_us");
        if (!current_session(params)) code="READ_STATUS_AGAIN";
        else if (output.channel[LEG_FL][JOINT_HIP_PITCH]!=CHANNEL_DISABLED
            || output.progress==OUTPUT_IN_PROGRESS) code="DISABLE_S14_AND_WAIT_BEFORE_OFFSET_CHANGE";
        else if (!cJSON_IsNumber(v) || !cJSON_IsNumber(p)) code="OFFSETS_MUST_BE_NUMBERS";
        else {
            const char *error=servo_configuration_set_s14_offsets(&installed,v->valuedouble,p->valuedouble);
            code=error ? error : "S14_OFFSETS_APPLIED";
            if (!error) {
                servo_feedback_refresh_joint(LEG_FL,JOINT_HIP_PITCH);
                control_epoch++; reply_accepted=1; //Old commands must reload the changed reference.
            }
        }
    } else if (same(command,"enable_hold") || same(command,"move_by")) {
        int l,j;
        if (!current_session(params)) code="READ_STATUS_AGAIN";
        else if (!integer(params,"leg",0,LEG_COUNT-1,&l) || !integer(params,"joint",0,JOINT_COUNT-1,&j)) code="BAD_JOINT";
        else if (same(command,"enable_hold")) {
            int whole=same(field(params,"mode"),"whole_robot");
            if (state!=DISABLED) code="DISABLE_BEFORE_CHANGING_HOLD_MODE";
            else if (!whole && !same(field(params,"mode"),"single_joint")) code="BAD_MODE";
            else {
                JointFeedbackSnapshot feedback; servo_feedback_get_snapshot(&feedback);
                in.action=OUTPUT_ENABLE_HOLD;
                int ok=1;
                for (int a=0;a<LEG_COUNT && ok;a++) for (int b=0;b<JOINT_COUNT && ok;b++) {
                    if (!whole && (a!=l || b!=j)) continue;
                    in.selected[a][b]=1;
                    in.targets.q_rad[a][b]=feedback.joint[a][b].value_rad;
                    if (!fresh(&feedback.joint[a][b],now)) {
                        code="INITIAL_FEEDBACK_NOT_VALID_OR_FRESH";
                        reply_detail.leg=a; reply_detail.joint=b; ok=0;
                    }
                }
                if (ok) {
                    reply_detail=servo_output_submit(&in,now); code=code_name(reply_detail.code);
                    if (reply_detail.code==OUTPUT_OK) {
                        whole_robot=whole; move_leg=l; move_joint=j; state=ENABLING;
                        pc_paused=0; reply_accepted=1;
                    } else if (reply_detail.code==OUTPUT_HARDWARE_ERROR) state=OUTPUT_FAULT;
                }
            }
        } else if (state!=HOLDING) code="NOT_HOLDING_OR_MOVE_BUSY";
        else {
            const cJSON *step=cJSON_GetObjectItemCaseSensitive(params,"delta_deg");
            if (!cJSON_IsNumber(step) || !isfinite(step->valuedouble) || step->valuedouble==0
                || fabs(step->valuedouble)>SERVO_TEST_MAX_STEP_DEG) code="STEP_OUTSIDE_BENCH_SETTING";
            else {
                ServoOutputReport output; servo_output_get_report(&output);
                in.action=OUTPUT_SET_TARGETS; in.selected[l][j]=1;
                in.targets.q_rad[l][j]=output.commanded[l][j].q_rad+step->valuedouble/RAD_TO_DEG;
                reply_detail=servo_output_check(&in); code=code_name(reply_detail.code);
                if (reply_detail.code==OUTPUT_OK) {
                    destination_q=in.targets.q_rad[l][j]; move_leg=l; move_joint=j;
                    last_move_us=now; state=MOVING; pc_paused=0; reply_accepted=1;
                }
            }
        }
    }
    snprintf(reply_code,sizeof(reply_code),"%s",code);
    if (!reply_accepted) explain_error(code,&reply_detail);
    cJSON_Delete(request);
}

//Shared initial configuration; startup only establishes LOW, never sends a pose.
void servo_test_app_initialize(void)
{
    servo_configuration_prepare(&installed);
    servo_feedback_initialize(&ROBOT_FEEDBACK_SETTINGS,&installed);
    ServoOutputResult r=servo_output_initialize(&installed,ROBOT_SERVO_PWM_GPIO);
    state=r.code==OUTPUT_OK ? DISABLED : OUTPUT_FAULT;
    whole_robot=pc_seen=pc_paused=reply_pending=0;
    move_leg=LEG_FR; move_joint=JOINT_HIP_PITCH;
    sequence=control_epoch=0; session=esp_random();
    last_pc_us=last_move_us=last_status_us=last_loop_us=max_loop_gap_us=0;
    last_error[0]=0;
    if (r.code!=OUTPUT_OK) explain_error(code_name(r.code),&r);
    communication_initialize(115200);
}

void servo_test_app_update(void)
{
    uint64_t now=clock_us();
    if (last_loop_us && now-last_loop_us>max_loop_gap_us) max_loop_gap_us=now-last_loop_us;
    last_loop_us=now;
    //Check PC loss before advancing a pending enable or ramp, even after a late loop.
    if (pc_seen && !pc_paused && now-last_pc_us>=SERVO_TEST_PC_TIMEOUT_US) {
        stop_remaining_move(); pc_paused=1; control_epoch++;
    }
    communication_update();
    char line[COMMUNICATION_RX_CAPACITY];
    if (communication_get_line(line,sizeof(line))==1) handle_line(line,now);
    servo_feedback_update(now);
    servo_output_update(now);
    ServoOutputReport output; servo_output_get_report(&output);
    if (output.progress==OUTPUT_FAILED) {
        if (state!=OUTPUT_FAULT) explain_error(code_name(output.result.code),&output.result);
        state=OUTPUT_FAULT;
    } else if (state==ENABLING && output.progress==OUTPUT_COMPLETED) state=HOLDING;
    else if (state==DISABLING && output.progress==OUTPUT_COMPLETED) state=DISABLED;
    if (state==MOVING && now-last_move_us>=SERVO_TEST_MOVE_PERIOD_US) {
        //q_next = q_last + bounded step; lateness lengthens the move, never jumps it.
        double q=output.commanded[move_leg][move_joint].q_rad;
        double max_step=SERVO_TEST_SPEED_DEG_S/RAD_TO_DEG*SERVO_TEST_MOVE_PERIOD_US/1000000.0;
        double error=destination_q-q;
        double next=fabs(error)<=max_step ? destination_q : q+copysign(max_step,error);
        ServoOutputInstruction in={}; in.instruction_seq=++sequence;
        in.action=OUTPUT_SET_TARGETS; in.selected[move_leg][move_joint]=1;
        in.targets.q_rad[move_leg][move_joint]=next;
        ServoOutputResult r=servo_output_submit(&in,now);
        last_move_us=now;
        if (r.code!=OUTPUT_OK) {
            state=r.code==OUTPUT_HARDWARE_ERROR ? OUTPUT_FAULT : HOLDING;
            explain_error(code_name(r.code),&r);
        } else if (next==destination_q) state=HOLDING;
    }
    if (communication_can_send()) {
        if (reply_pending) send_message(now,1);
        else if (pc_seen && now-last_status_us>=SERVO_TEST_STATUS_US) send_message(now,0);
    }
}
