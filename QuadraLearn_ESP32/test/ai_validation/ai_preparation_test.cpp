/*
 * AI VALIDATION ONLY: optional software tests, no board or serial port accessed.
 * Real geometry, limits, preparation maths and JSON routing; simulated output/UART.
 * Physical arrival/balance are not tested by these checks.
 */
#include "locomotion.h"
#include "locomotion_settings.h"
#include "internal/standing_posture.h"
#include "forward_kinematics.h"
#include "coordinate_transform.h"
#include "request_router.h"
#include "communication.h"
#include "internal/locomotion_protocol.h"
#include "Arduino.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <fstream>

AiSerial Serial;
static int checks, instructions;
#define CHECK(x) do { checks++; if(!(x)) { std::fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); std::exit(1); } } while(0)
static ServoConfiguration installed;
static LocomotionConfig config;
static JointFeedbackSnapshot feedback;
static ImuSnapshot imu;
static ServoOutputReport output;
static ServoOutputInstruction instruction;
static uint64_t now_us=1000000;
static uint32_t request_number=1;

static RequestContext request(void) { RequestContext r={request_number++,now_us}; return r; }
static LocomotionStatus state(void) { LocomotionStatus s;locomotion_get_status(&s);return s; }
static void fresh(void)
{
    for(int l=0;l<4;l++) for(int j=0;j<3;j++) feedback.joint[l][j].sampled_at_us=now_us;
}
#ifndef AI_TEST_ATTITUDE
#define AI_TEST_ATTITUDE 0
#endif
static void setup(void)
{
    CHECK(servo_configuration_prepare(&installed)==12);
    locomotion_settings_prepare(&config,&installed);
#ifdef AI_TEST_NONZERO_PD
    //Explicit fixture for correction tests; real robot gains may all be zero.
    config.attitude.kp[0]=config.attitude.kp[1]=0.35;
    config.attitude.kd_s[0]=config.attitude.kd_s[1]=0.04;
#endif
    config.attitude.enabled=AI_TEST_ATTITUDE!=0; //Keep existing open-loop regression cases separate.
#ifndef AI_TEST_USER_ATTITUDE
    //The original PID tests exercise I=0 first, independently of tuned robot defaults.
    config.attitude.ki_per_s[0]=config.attitude.ki_per_s[1]=0;
#endif
    for(int l=0;l<4;l++) for(int j=0;j<3;j++) {
        const ServoJointLimits *v=&installed.joint[l][j].limits;
        CHECK(v->available);
        feedback.joint[l][j].quality=MEASUREMENT_VALID;
        feedback.joint[l][j].value_rad=v->joint_min_rad+(0.30+0.07*l)*(v->joint_max_rad-v->joint_min_rad);
        output.channel[l][j]=CHANNEL_DISABLED;
    }
    CHECK(locomotion_initialize(&config,1234)==LOCO_OK);
    fresh();locomotion_update(now_us,&feedback,&imu,&output,&instruction);
    CHECK(instruction.action==OUTPUT_NO_CHANGE);
}
static void acknowledge(void)
{
    output.instruction_seq=instruction.instruction_seq;output.progress=OUTPUT_COMPLETED;
    for(int l=0;l<4;l++) for(int j=0;j<3;j++) {
        if(instruction.action==OUTPUT_DISABLE_PWM) output.channel[l][j]=CHANNEL_DISABLED;
        else if(instruction.action!=OUTPUT_NO_CHANGE) {
            output.channel[l][j]=CHANNEL_ENABLED;
            output.commanded[l][j].available=1;
            output.commanded[l][j].q_rad=instruction.targets.q_rad[l][j];
        }
    }
}
static void tick(uint64_t dt=20000, int ack=1)
{
    now_us+=dt;fresh();locomotion_update(now_us,&feedback,&imu,&output,&instruction);
    if(instruction.action!=OUTPUT_NO_CHANGE) {
        instructions++;
        if(ack) acknowledge();
        else { output.instruction_seq=instruction.instruction_seq;output.progress=OUTPUT_IN_PROGRESS; }
    }
}
static void disable(void)
{
    RequestContext r=request();CHECK(locomotion_disable_pwm(&r).accepted);
    tick();tick();CHECK(state().state==STATE_DISABLED);
    for(int l=0;l<4;l++) for(int j=0;j<3;j++) CHECK(output.channel[l][j]==CHANNEL_DISABLED);
}
static void prepare(void)
{
    RequestContext r=request();CHECK(locomotion_prepare(&r).accepted);
    CHECK(state().command[CMD_PREPARE].latest.request_id==r.request_id);
    CHECK(state().command[CMD_PREPARE].latest.result==OP_IN_PROGRESS);
    tick();CHECK(instruction.action==OUTPUT_ENABLE_HOLD);
    for(int l=0;l<4;l++) for(int j=0;j<3;j++) CHECK(instruction.targets.q_rad[l][j]==feedback.joint[l][j].value_rad);
    tick();CHECK(state().command[CMD_PREPARE].latest.stage==STAGE_MOVING_TO_STAND);
}

static void math_case(void)
{
    setup(); JointAngles q;
    //The real installed limits must admit the default nominal pose for all legs.
    RequestResult r=standing_calculate_targets(&config,&config.initial_posture,&q);
    if(!r.accepted) std::printf("Default target code %d leg %d joint %d q %.6f bounds %.6f %.6f\n",r.code,r.leg,r.joint,r.angle_rad,r.minimum_rad,r.maximum_rad);
    CHECK(r.accepted);
    const char *names[]={"FL","FR","RL","RR"};
    for(int l=0;l<4;l++) {
        double p[3];CHECK(leg_foot_position(&ROBOT_GEOMETRY.leg[l],q.q_rad[l],p));
        CHECK(std::fabs(p[0]-config.nominal_foot_xy_m[l][0])<1e-8);
        CHECK(std::fabs(p[1]-config.nominal_foot_xy_m[l][1])<1e-8);
        CHECK(std::fabs(p[2]+config.initial_posture.height_m-ROBOT_GEOMETRY.leg[l].ball_radius_m)<1e-8);
        const double degrees=180.0/3.14159265358979323846;
        std::printf("%s nominal q [deg]: %.3f %.3f %.3f\n",names[l],q.q_rad[l][0]*degrees,q.q_rad[l][1]*degrees,q.q_rad[l][2]*degrees);
    }
    //A modest tilt still puts all foot bottoms on the same planned WORLD plane.
    PostureCommand tilted=config.initial_posture;tilted.height_m=0.15;tilted.roll_rad=0.02;tilted.pitch_rad=-0.02;
    JointAngles qt;CHECK(standing_calculate_targets(&config,&tilted,&qt).accepted);
    double R[3][3],b[3]={0,0,tilted.height_m};CHECK(body_rotation_matrix(0,tilted.pitch_rad,tilted.roll_rad,R)==KINEMATICS_OK);
    for(int l=0;l<4;l++) { double p[3],w[3];CHECK(leg_foot_position(&ROBOT_GEOMETRY.leg[l],qt.q_rad[l],p));
        CHECK(point_body_to_world(p,b,R,w)==KINEMATICS_OK);
        CHECK(std::fabs(w[0]-config.nominal_foot_xy_m[l][0])<1e-8);
        CHECK(std::fabs(w[1]-config.nominal_foot_xy_m[l][1])<1e-8);
        CHECK(std::fabs(w[2]-ROBOT_GEOMETRY.leg[l].ball_radius_m)<1e-8); }
    JointAngles start;
    for(int l=0;l<4;l++) for(int j=0;j<3;j++) start.q_rad[l][j]=feedback.joint[l][j].value_rad;
    StandingTransition ramp;standing_begin(&config,&start,&q,now_us,&ramp);
    CHECK(ramp.duration_s>=config.preparation_min_duration_s);
    JointAngles previous=start,sample;
    //Full path: speed, bounds and pulse conversion, not just endpoint agreement.
    for(int k=0;k<=1000;k++) {
        uint64_t t=now_us+(uint64_t)(ramp.duration_s*1e6*k/1000.0);
        standing_update(&ramp,t,&sample);CHECK(standing_check_targets(&config,&sample).accepted);
        for(int l=0;l<4;l++) for(int j=0;j<3;j++) {
            double a=sample.q_rad[l][j],s=start.q_rad[l][j],g=q.q_rad[l][j];
            CHECK(a>=std::fmin(s,g)-1e-12 && a<=std::fmax(s,g)+1e-12);
            CHECK(std::fabs(a-previous.q_rad[l][j])<=config.max_joint_speed_rad_s*ramp.duration_s/1000.0+1e-6);
        }
        previous=sample;
    }
    CHECK(standing_update(&ramp,now_us+(uint64_t)std::ceil(ramp.duration_s*1e6),&sample));
    CHECK(std::memcmp(&q,&sample,sizeof(q))==0);
}

static void lifecycle_case(void)
{
    setup();RequestContext r=request();CHECK(locomotion_confirm_on_floor(&r).code==LOCO_NOT_ALLOWED);
    CHECK(locomotion_stop(&r).code==LOCO_NOT_ON_FLOOR);
    CHECK(locomotion_start(&r).code==LOCO_NOT_READY);
    prepare();
    //Later failed feedback must not change the captured ramp or disable PWM.
    feedback.joint[0][1].quality=MEASUREMENT_UNAVAILABLE;
    feedback.joint[0][1].value_rad=NAN;
    for(int i=0;i<2000 && state().state==STATE_PREPARING;i++) tick();
    CHECK(state().state==STATE_WAITING_FOR_FLOOR && state().prepared);
    CHECK(state().command[CMD_PREPARE].latest.result==OP_COMPLETED);
    CHECK(state().problem[LOCO_FEEDBACK_INVALID].severity==SEVERITY_WARNING);
    CHECK(state().problem[LOCO_FEEDBACK_INVALID].active);
    CHECK(!state().leg[0].valid);
    r=request();CHECK(locomotion_confirm_on_floor(&r).accepted);
    CHECK(state().state==STATE_STANDING && state().floor_confirmed);
    CHECK(!state().start_active && state().ready_for_start);
    CHECK(state().leg[0].valid && !state().leg[0].touchdown);
    CHECK(locomotion_set_posture(&r,&config.initial_posture).accepted);
    tick(); //Already at this posture; no movement or extra output is required.
    r=request();
    CHECK(locomotion_stop(&r).code==LOCO_ALREADY_STOPPED);
    int before=instructions;locomotion_notify_control_loss(now_us);tick();
    CHECK(state().state==STATE_STANDING && instructions==before);
    //Shutdown requires the matching acknowledgement, not just a request.
    r=request();CHECK(locomotion_disable_pwm(&r).accepted);tick(20000,0);
    CHECK(state().state==STATE_DISABLING_PWM);CHECK(!state().floor_confirmed);
    ServoOutputInstruction saved=instruction;
    output.instruction_seq=0;tick(1000,0);CHECK(state().state==STATE_DISABLING_PWM);
    instruction=saved;acknowledge();tick();CHECK(state().state==STATE_DISABLED);
    CHECK(!state().prepared && !state().leg[0].valid);
}

static void faults_case(void)
{
    setup();RequestContext r=request();
    feedback.joint[2][1].quality=MEASUREMENT_UNAVAILABLE;tick();
    CHECK(locomotion_prepare(&r).code==LOCO_TIMING_ERROR);r=request();
    RequestResult result=locomotion_prepare(&r);CHECK(result.code==LOCO_FEEDBACK_INVALID && result.leg==LEG_RL);
    feedback.joint[2][1].quality=MEASUREMENT_VALID;fresh();
    feedback.joint[1][2].sampled_at_us=1;
    locomotion_update(now_us,&feedback,&imu,&output,&instruction);
    result=locomotion_prepare(&r);CHECK(result.code==LOCO_FEEDBACK_STALE && result.joint==JOINT_KNEE_PITCH);
    tick();r=request();double saved=feedback.joint[0][0].value_rad;
    feedback.joint[0][0].value_rad=installed.joint[0][0].limits.joint_max_rad+0.1;tick();r=request();
    result=locomotion_prepare(&r);CHECK(result.code==LOCO_JOINT_LIMIT && result.has_angle_details);
    CHECK(instructions==0);feedback.joint[0][0].value_rad=saved;tick();
    r=request();PostureCommand bad=config.initial_posture;bad.height_m=1;
    CHECK(!locomotion_set_posture(&r,&bad).accepted);CHECK(state().requested_posture.height_m==config.initial_posture.height_m);
    prepare();int count=instructions;
    tick(config.max_update_gap_us+1);CHECK(state().state==STATE_FAULT_HOLD);
    CHECK(state().last_fault.code==LOCO_TIMING_ERROR && instructions==count);
    r=request();CHECK(!locomotion_prepare(&r).accepted);tick();CHECK(instructions==count);
    disable();
    //Loss before enable acknowledgement cancels preparation; no automatic enable retry.
    r=request();CHECK(locomotion_prepare(&r).accepted);tick(20000,0);count=instructions;
    locomotion_notify_control_loss(now_us);output.progress=OUTPUT_CANCELLED;tick();
    CHECK(state().last_fault.code==LOCO_CONTROL_LINK_LOST && instructions==count);
    r=request();CHECK(!locomotion_prepare(&r).accepted);disable();
    //Output failure stops targets and records the affected channel.
    prepare();tick(20000,0);output.progress=OUTPUT_FAILED;output.result.leg=3;output.result.joint=0;
    count=instructions;tick();CHECK(state().last_fault.code==LOCO_OUTPUT_ERROR);
    CHECK(instructions==count && state().problem[LOCO_OUTPUT_ERROR].affected_joint[3][0]);
    disable();CHECK(!state().problem[LOCO_OUTPUT_ERROR].active && state().last_fault.valid);
}

static cJSON *exchange(const std::string &text, int expected_id=-1)
{
    Serial.input+=text+"\n";
    cJSON *found=NULL;
    for(int i=0;i<300;i++) {
        now_us+=100;communication_update();request_router_update(now_us);communication_update();
        size_t newline;
        while((newline=Serial.output.find('\n'))!=std::string::npos) {
            std::string line=Serial.output.substr(0,newline);Serial.output.erase(0,newline+1);
            cJSON *o=cJSON_Parse(line.c_str());CHECK(o!=NULL);
            const char *type=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o,"type"));
            const cJSON *id=cJSON_GetObjectItemCaseSensitive(o,"id");
            if(type && std::strcmp(type,"reply")==0 && (expected_id<0 || (id && id->valuedouble==expected_id))) {
                cJSON_Delete(found);found=o;
            } else cJSON_Delete(o);
        }
    }
    CHECK(found!=NULL);return found;
}
static void expect(const char *text, const char *code, int accepted)
{
    cJSON *o=exchange(text);CHECK(std::strcmp(cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o,"code")),code)==0);
    CHECK(cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(o,"accepted"))==accepted);cJSON_Delete(o);
}
static std::string wire(int id,const char *module,const char *command,const char *params="{}")
{
    char text[1024];
    std::snprintf(text,sizeof(text),"{\"version\":1,\"type\":\"request\",\"id\":%d,\"module\":\"%s\",\"command\":\"%s\",\"params\":%s}",id,module,command,params);
    return text;
}
static void protocol_case(const char *fixture)
{
    setup();communication_initialize(115200);request_router_initialize(&ROBOT_COMMUNICATION_SETTINGS,&config);
    expect("{broken","COMM_BAD_JSON",0);
    expect("{\"version\":2,\"type\":\"request\",\"id\":1,\"module\":\"locomotion\",\"command\":\"prepare\",\"params\":{}}","COMM_UNSUPPORTED_VERSION",0);
    expect("{\"version\":1,\"type\":\"request\",\"id\":1,\"id\":2,\"module\":\"locomotion\",\"command\":\"prepare\",\"params\":{}}","COMM_BAD_REQUEST",0);
    expect(wire(1,"servo_test","enable").c_str(),"COMM_UNKNOWN_MODULE",0);
    expect(wire(1,"locomotion","prepare").c_str(),"LOCO_CONTROL_LINK_LOST",0);
    expect(wire(2,"system","get_info").c_str(),"COMM_OK",1);
    expect(wire(3,"system","heartbeat").c_str(),"COMM_OK",1);
    expect(wire(4,"locomotion","set_posture","{\"height_m\":\"0.16\",\"roll_rad\":0,\"pitch_rad\":0}").c_str(),"COMM_BAD_PARAMS",0);
    tick(); //Supply fresh snapshots; the router cannot acquire them.
    int before=instructions;
    expect(wire(5,"locomotion","prepare").c_str(),"LOCO_OK",1);
    CHECK(instructions==before && state().command[CMD_PREPARE].latest.result==OP_IN_PROGRESS);
    cJSON *status=exchange(wire(6,"locomotion","get_status"),6);
    CHECK(instructions==before);CHECK(cJSON_IsObject(cJSON_GetObjectItemCaseSensitive(status,"status")));
    if(fixture && *fixture) { char *json=cJSON_PrintUnformatted(status);std::ofstream f(fixture);f<<json;cJSON_free(json); }
    cJSON_Delete(status);
    //A late heartbeat must not hide an earlier loss.
    now_us+=ROBOT_COMMUNICATION_SETTINGS.heartbeat_timeout_us+1;
    expect(wire(7,"system","heartbeat").c_str(),"COMM_OK",1);
    ControlLinkSnapshot link;request_router_get_link_snapshot(&link);CHECK(link.healthy && link.loss_count==1);
    locomotion_notify_control_loss(now_us);tick();CHECK(state().state==STATE_FAULT_HOLD);
    expect(wire(8,"locomotion","disable_pwm").c_str(),"LOCO_OK",1);
    CHECK(state().state==STATE_DISABLING_PWM);tick();tick();CHECK(state().state==STATE_DISABLED);
    //Long lines and trailing garbage cannot become commands.
    expect((std::string(COMMUNICATION_RX_CAPACITY+100,'x')).c_str(),"COMM_LINE_TOO_LONG",0);
    expect("{\"version\":1} garbage","COMM_BAD_JSON",0);
    CHECK(instructions==1); //Only explicit disable; no automatic enable.
}

int main(int argc,char **argv)
{
    const char *name=argc>1 ? argv[1] : "math";
    if(std::strcmp(name,"math")==0) math_case();
    else if(std::strcmp(name,"lifecycle")==0) lifecycle_case();
    else if(std::strcmp(name,"faults")==0) faults_case();
    else if(std::strcmp(name,"protocol")==0) protocol_case(argc>2 ? argv[2] : "");
    else {
        CHECK(locomotion_initialize(NULL,1)==LOCO_INVALID_CONFIGURATION);
        locomotion_update(1,&feedback,&imu,&output,&instruction);
        locomotion_update(2,&feedback,&imu,&output,&instruction);
        CHECK(instruction.action==OUTPUT_NO_CHANGE);
    }
    std::printf("%s: %d software checks passed; no physical PWM.\n",name,checks);
    return 0;
}
