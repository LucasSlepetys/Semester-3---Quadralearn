/*
 * AI VALIDATION ONLY: crawl/return against real geometry with mocked sensors/output.
 * Checks phase continuity, support, limits, rate caps and explicit stop/recovery.
 * No physical PWM, connection, contact detection or hardware commissioning.
 */
#define AI_TEST_ATTITUDE 1
#define AI_TEST_USER_ATTITUDE 1
#define main previous_preparation_main
#include "ai_preparation_test.cpp"
#undef main
#include "internal/crawl_controller.h"
#include "../../src/bench/crawl_test/crawl_test_app.h"
static bool adapter;
static uint64_t previous_target_us;

static void control(uint64_t dt=2000,int ack=1)
{
    imu.roll.quality=imu.pitch.quality=imu.gyro.quality=MEASUREMENT_VALID;
    imu.roll.sampled_at_us=imu.pitch.sampled_at_us=imu.gyro.sampled_at_us=now_us+dt;
    imu.reference_epoch=1;
    ServoOutputReport old=output;tick(dt,ack);
    if(adapter) crawl_test_app_update(now_us,true);
    CHECK(instruction.action!=OUTPUT_DISABLE_PWM);
    double cap=config.max_joint_speed_rad_s;
    //Serial exchanges can delay a call: check the real time between output batches.
    if(instruction.action==OUTPUT_SET_TARGETS) {
        if(previous_target_us) for(int l=0;l<4;l++) for(int j=0;j<3;j++)
            CHECK(fabs(instruction.targets.q_rad[l][j]-old.commanded[l][j].q_rad)<=cap*(now_us-previous_target_us)*1e-6+1e-8);
        previous_target_us=now_us;
    }
}
static void grounded(void)
{
    setup();prepare();
    for(int n=0;n<2000 && state().state==STATE_PREPARING;n++) tick();
    CHECK(state().state==STATE_WAITING_FOR_FLOOR);previous_target_us=now_us;control(0);
    RequestContext r=request();CHECK(locomotion_confirm_on_floor(&r).accepted);control();
    CHECK(state().ready_for_start);
}
static void healthy(void)
{
    LocomotionStatus s=state();
    if(s.state==STATE_FAULT_HOLD || s.state==STATE_FAULT_STOPPING) {
        std::printf("FAULT %s t=%.3f phase=%d steps=%u legmask=%d%d%d%d ref %.4f %.4f body %.4f %.4f\n",
            locomotion_protocol_code_name(s.last_fault.code),now_us*1e-6,s.crawl.phase,s.crawl.step_count,
            s.leg[0].phase,s.leg[1].phase,s.leg[2].phase,s.leg[3].phase,s.crawl.reference_xy_W_m[0],
            s.crawl.reference_xy_W_m[1],s.crawl.body_origin_W_m[0],s.crawl.body_origin_W_m[1]);
    }
    CHECK(s.state!=STATE_FAULT_HOLD && s.state!=STATE_FAULT_STOPPING);
    int up=0;for(int l=0;l<4;l++) if(s.leg[l].phase==PHASE_SWING) ++up;CHECK(up<=1);
    if(up) CHECK(s.crawl.predicted_margin_m>=config.support.margin_m+config.support.com_allowance_m-1e-9);
    CHECK(fabs(s.crawl.body_origin_W_m[2]-config.initial_posture.height_m)<1e-10);
}
static void start(double v=.0005,double w=0)
{
    MotionCommand m={v,w};RequestContext r=request();CHECK(locomotion_set_motion(&r,&m).accepted);
    r=request();CHECK(locomotion_start(&r).accepted);
}
static void stop_complete(void)
{
    RequestContext r=request();CHECK(locomotion_stop(&r).accepted);uint32_t id=r.request_id;
    CHECK(!state().start_active);
    CHECK(locomotion_start(&r).code==LOCO_STOPPING);
    CHECK(locomotion_set_posture(&r,&config.initial_posture).code==LOCO_STOPPING);
    CHECK(locomotion_stop(&r).code==LOCO_ALREADY_STOPPING);
    for(int n=0;n<150000 && state().command[CMD_STOP].latest.result==OP_IN_PROGRESS;n++) {control();healthy();}
    LocomotionStatus s=state();CHECK(s.command[CMD_STOP].latest.request_id==id);
    CHECK(s.command[CMD_STOP].latest.result==OP_COMPLETED && s.state==STATE_STANDING && !s.start_active);
    for(int l=0;l<4;l++) {
        CrawlPose p={};memcpy(p.reference_xy_W_m,s.crawl.reference_xy_W_m,sizeof(p.reference_xy_W_m));p.heading_rad=s.crawl.heading_rad;
        double foot[3];crawl_nominal_foot(&config,&p,(LegId)l,foot);
        CHECK(hypot(foot[0]-s.crawl.foot_bottom_W_m[l][0],foot[1]-s.crawl.foot_bottom_W_m[l][1])<=config.crawl.nominal_tolerance_m+1e-9);
        CHECK(s.crawl.foot_bottom_W_m[l][2]==0 && s.leg[l].phase==PHASE_STANCE);
    }
    CHECK(hypot(s.crawl.support_shift_W_m[0],s.crawl.support_shift_W_m[1])<1e-8);
    r=request();CHECK(locomotion_stop(&r).code==LOCO_ALREADY_STOPPED);
}
static void cycles_case(double v,double w)
{
    grounded();start(v,w);LocomotionStatus previous=state();unsigned lifts=0;
    static const int order[]={LEG_FR,LEG_RR,LEG_FL,LEG_RL};
    for(int n=0;n<250000 && state().crawl.cycle_count<3;n++) {
        control();healthy();LocomotionStatus s=state();
        for(int l=0;l<4;l++) {
            if(s.leg[l].lift_off) {CHECK(l==order[lifts%4]);++lifts;}
            if(previous.leg[l].phase==PHASE_STANCE && s.leg[l].phase==PHASE_STANCE)
                for(int k=0;k<3;k++) CHECK(fabs(s.crawl.foot_bottom_W_m[l][k]-previous.crawl.foot_bottom_W_m[l][k])<1e-12);
        }
        previous=s;
    }
    CHECK(state().crawl.cycle_count==3 && lifts==12);
    if(v>0) CHECK(state().crawl.reference_xy_W_m[0]>v*config.crawl.cycle_s*2.9);
    if(v<0) CHECK(state().crawl.reference_xy_W_m[0]<v*config.crawl.cycle_s*2.9);
    if(w!=0) CHECK(fabs(state().crawl.heading_rad)>fabs(w)*config.crawl.cycle_s*2.9);
    std::printf("3 cycles: %.2fs travel %.2f %.2f mm heading %.2f deg\n",now_us*1e-6,
        state().crawl.reference_xy_W_m[0]*1000,state().crawl.reference_xy_W_m[1]*1000,state().crawl.heading_rad*180/acos(-1.));
    stop_complete();start(v,w);
    for(int n=0;n<30000 && state().crawl.step_count==12;n++) {control();healthy();}
    CHECK(state().crawl.step_count==13);stop_complete();
}
static void stop_phase_case(int phase)
{
    grounded();start();
    for(int n=0;n<30000 && state().crawl.phase!=phase;n++) control();
    CHECK(state().crawl.phase==phase);stop_complete();
}
static void pause_case(void)
{
    grounded();start();
    for(int n=0;n<30000 && state().crawl.phase!=CRAWL_MOVE;n++) control();
    CHECK(state().crawl.phase==CRAWL_MOVE);
    MotionCommand m={0,0};RequestContext r=request();CHECK(locomotion_set_motion(&r,&m).accepted);
    for(int n=0;n<30000 && state().state!=STATE_STANDING;n++) {control();healthy();}
    CHECK(state().start_active && state().crawl.all_feet_down);uint32_t steps=state().crawl.step_count;
    for(int n=0;n<2000;n++) control();
    CHECK(state().crawl.step_count==steps);
    m.forward_m_s=-.0005;r=request();CHECK(locomotion_set_motion(&r,&m).accepted);
    for(int n=0;n<30000 && state().crawl.step_count==steps;n++) {control();healthy();}
    CHECK(state().crawl.step_count==steps+1);stop_complete();
}
static void fault_case(void)
{
    grounded();start();
    for(int n=0;n<30000 && state().crawl.phase!=CRAWL_MOVE;n++) control();
    feedback.joint[0][0].quality=MEASUREMENT_READ_ERROR;control();healthy();
    imu.roll.sampled_at_us=now_us-config.attitude.max_imu_age_us-1;tick(2000);
    CHECK(state().state==STATE_FAULT_HOLD && state().last_fault.code==LOCO_IMU_STALE);
    int count=instructions;for(int n=0;n<100;n++) control();CHECK(instructions==count);
    RequestContext r=request();CHECK(!locomotion_start(&r).accepted);
    CHECK(!locomotion_set_posture(&r,&config.initial_posture).accepted);
    stop_complete(); //Explicit Stop lands from the held pose, then restores nominal.
    start();for(int n=0;n<500;n++) control();locomotion_notify_control_loss(now_us);control();
    CHECK(state().state==STATE_FAULT_HOLD && !state().start_active);
    count=instructions;for(int n=0;n<100;n++) control();CHECK(instructions==count);
    stop_complete();
}
static void commands_case(void)
{
    grounded();start();
    RequestContext r=request();MotionCommand bad={1,0};
    CHECK(locomotion_set_motion(&r,&bad).code==LOCO_RATE_LIMIT);
    CHECK(state().requested_motion.forward_m_s==.0005);
    CHECK(locomotion_select_gait(&r,GAIT_TROT).code==LOCO_UNSUPPORTED_GAIT);
    for(int n=0;n<30000 && state().crawl.phase!=CRAWL_MOVE;n++) control();
    CHECK(state().crawl.phase==CRAWL_MOVE);
    CrawlStatus held=state().crawl;
    //An unacknowledged instruction cannot move public phase or contact memory.
    for(int n=0;n<20;n++) {
        control(2000,0);
        if(instruction.action==OUTPUT_SET_TARGETS) break;
    }
    CHECK(instruction.action==OUTPUT_SET_TARGETS);ServoOutputInstruction pending=instruction;
    held=state().crawl;control(2000,0);
    CHECK(memcmp(held.foot_bottom_W_m,state().crawl.foot_bottom_W_m,sizeof(held.foot_bottom_W_m))==0);
    instruction=pending;acknowledge();control();
    MotionCommand zero={0,0},reverse={-.0005,0};r=request();CHECK(locomotion_set_motion(&r,&zero).accepted);
    r=request();CHECK(locomotion_set_motion(&r,&reverse).accepted);
    unsigned steps=state().crawl.step_count;
    for(int n=0;n<30000 && state().crawl.step_count==steps;n++) {control();healthy();}
    CHECK(state().crawl.all_feet_down && state().start_active);
    CHECK(state().crawl.foot_bottom_W_m[LEG_FR][0]>config.nominal_foot_xy_m[LEG_FR][0]);
    for(int n=0;n<30000 && state().crawl.step_count==steps+1;n++) {control();healthy();}
    CHECK(state().crawl.step_count==steps+2);
    r=request();CHECK(locomotion_stop(&r).accepted);
    MotionCommand stored={.0004,0};r=request();CHECK(locomotion_set_motion(&r,&stored).accepted);
    for(int n=0;n<150000 && state().command[CMD_STOP].latest.result==OP_IN_PROGRESS;n++) {control();healthy();}
    CHECK(state().command[CMD_STOP].latest.result==OP_COMPLETED && !state().start_active);
    steps=state().crawl.step_count;for(int n=0;n<3000;n++) control();CHECK(state().crawl.step_count==steps);
    //Stop during a new posture change lets that accepted adjustment finish first.
    PostureCommand goal=config.initial_posture;goal.height_m-=.003;r=request();CHECK(locomotion_set_posture(&r,&goal).accepted);
    control();r=request();CHECK(locomotion_stop(&r).accepted);
    for(int n=0;n<10000 && state().command[CMD_STOP].latest.result==OP_IN_PROGRESS;n++) control();
    CHECK(state().command[CMD_SET_POSTURE].latest.result==OP_COMPLETED);
    CHECK(state().command[CMD_STOP].latest.result==OP_COMPLETED);
    CHECK(fabs(state().planned_posture.height_m-goal.height_m)<1e-10);
}
static void margin_case(void)
{
    grounded();start();
    for(int n=0;n<30000 && state().crawl.phase!=CRAWL_MOVE;n++) control();
    //Fault injection: strict support rule must not send an invalid landing or disable.
    double margin=config.support.margin_m;config.support.margin_m=.20;int before=instructions;
    for(int n=0;n<2000 && state().state!=STATE_FAULT_HOLD;n++) control();
    CHECK(state().state==STATE_FAULT_HOLD && state().last_fault.code==LOCO_SUPPORT_MARGIN);
    CHECK(instructions==before);
    config.support.margin_m=margin;stop_complete();
}
static void limited_hold(void)
{
    for(int n=0;n<150000;n++) {
        control();healthy();
        if(state().state==STATE_STANDING && state().requested_motion.forward_m_s==0
            && state().requested_motion.yaw_rate_rad_s==0) break;
    }
    CHECK(state().state==STATE_STANDING && state().crawl.all_feet_down && state().start_active);
    CHECK(state().requested_motion.forward_m_s==0 && state().requested_motion.yaw_rate_rad_s==0);
    CrawlStatus held=state().crawl;uint32_t stop_id=state().command[CMD_STOP].latest.request_id;
    //No hidden nominal return or fifth lift during an additional five-second hold.
    for(int n=0;n<2500;n++) {
        control();healthy();
        CHECK(state().crawl.step_count==held.step_count && state().crawl.all_feet_down);
        CHECK(memcmp(state().crawl.foot_bottom_W_m,held.foot_bottom_W_m,sizeof(held.foot_bottom_W_m))==0);
        CHECK(state().command[CMD_STOP].latest.request_id==stop_id);
    }
}
static void adapter_begin(void)
{
    grounded();communication_initialize(115200);request_router_initialize(&ROBOT_COMMUNICATION_SETTINGS,&config);
    crawl_test_app_initialize();adapter=true;
    expect(wire(1,"system","heartbeat").c_str(),"COMM_OK",1);control();
}
static void adapter_case(const char *fixture)
{
    grounded();communication_initialize(115200);request_router_initialize(&ROBOT_COMMUNICATION_SETTINGS,&config);
    expect(wire(1,"crawl_test","run","{\"cycles\":1,\"duration_s\":0}").c_str(),"COMM_UNKNOWN_MODULE",0);control();
    crawl_test_app_initialize();adapter=true;
    cJSON *info=exchange(wire(2,"system","get_info"),2);control();
    expect(wire(3,"system","heartbeat").c_str(),"COMM_OK",1);control();
    char params[160];snprintf(params,sizeof(params),"{\"cycles\":1,\"duration_s\":0,\"forward_m_s\":%.9f,\"yaw_rate_rad_s\":0}",config.crawl.default_forward_m_s);
    expect(wire(4,"crawl_test","run",params).c_str(),"LOCO_OK",1);control();
    uint64_t began=now_us;
    double stride=config.crawl.default_forward_m_s*config.crawl.cycle_s;
    limited_hold();
    CHECK(state().crawl.step_count==4 && state().crawl.cycle_count==1);
    CHECK(state().command[CMD_STOP].latest.result==OP_NONE);
    CHECK(fabs(state().crawl.reference_xy_W_m[0]-stride)<1e-10);
    CHECK(now_us-began<10000000); //Fast default cycle, plus five seconds held.
    std::printf("One default cycle: %.2fs, travel %.1f mm (excludes 5s hold)\n",(now_us-began)*1e-6-5,
        state().crawl.reference_xy_W_m[0]*1000);
    cJSON *message=exchange(wire(6,"locomotion","get_status"),6);control();
    cJSON *status_object=cJSON_GetObjectItemCaseSensitive(message,"status");
    cJSON *test=cJSON_GetObjectItemCaseSensitive(status_object,"crawl_test");
    CHECK(cJSON_IsObject(test));
    CHECK(strcmp(cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(test,"result")),"COMPLETED_HOLD")==0);
    CHECK(cJSON_GetObjectItemCaseSensitive(test,"completed_steps")->valueint==4);
    if(fixture && *fixture) {
        char buffer[COMMUNICATION_TX_CAPACITY];std::ofstream f(fixture);
        CHECK(cJSON_PrintPreallocated(info,buffer,sizeof(buffer)-1,0));f<<buffer<<"\n";
        CHECK(cJSON_PrintPreallocated(message,buffer,sizeof(buffer)-1,0));f<<buffer<<"\n";
        std::printf("Crawl reply %zu bytes; LocomotionStatus %zu bytes\n",strlen(buffer),sizeof(LocomotionStatus));
    }
    cJSON_Delete(info);cJSON_Delete(message);
    //Another Run starts from this held footprint, with no preceding nominal return.
    expect(wire(7,"system","heartbeat").c_str(),"COMM_OK",1);control();
    expect(wire(8,"crawl_test","run",params).c_str(),"LOCO_OK",1);control();
    limited_hold();CHECK(state().crawl.step_count==8);
    CHECK(fabs(state().crawl.reference_xy_W_m[0]-2*stride)<1e-10);
    uint64_t stop_at=now_us;stop_complete();
    std::printf("Explicit nominal return: %.2fs\n",(now_us-stop_at)*1e-6);
    //A timed attempt also finishes by zero-and-hold, never an automatic Stop.
    expect(wire(9,"system","heartbeat").c_str(),"COMM_OK",1);control();
    uint32_t previous=state().command[CMD_STOP].latest.request_id;
    expect(wire(10,"crawl_test","run","{\"cycles\":0,\"duration_s\":4,\"forward_m_s\":0.0015,\"yaw_rate_rad_s\":0}").c_str(),"LOCO_OK",1);control();
    limited_hold();CHECK(state().command[CMD_STOP].latest.request_id==previous);
}
static void adapter_zero_case(void)
{
    adapter_begin();
    expect(wire(2,"crawl_test","run","{\"cycles\":1,\"duration_s\":0,\"forward_m_s\":0.0015,\"yaw_rate_rad_s\":0}").c_str(),"LOCO_OK",1);control();
    for(int n=0;n<50000 && !(state().crawl.step_count==3 && state().crawl.phase==CRAWL_LIFT);n++) {control();healthy();}
    CHECK(state().crawl.step_count==3 && state().crawl.phase==CRAWL_LIFT);
    //Reproduce the physical report: zero during the last swing must win over the limit.
    expect(wire(3,"locomotion","set_motion","{\"forward_m_s\":0,\"yaw_rate_rad_s\":0}").c_str(),"LOCO_OK",1);control();
    uint64_t zero_at=now_us;limited_hold();
    std::printf("Zero during last lift to held stance: %.2fs\n",(now_us-zero_at)*1e-6-5);
    CHECK(now_us-zero_at<11000000); //Finish the existing swing, then five seconds held.
    CHECK(state().crawl.step_count==4 && state().command[CMD_STOP].latest.result==OP_NONE);
    cJSON *message=exchange(wire(4,"locomotion","get_status"),4);control();
    cJSON *test=cJSON_GetObjectItemCaseSensitive(cJSON_GetObjectItemCaseSensitive(message,"status"),"crawl_test");
    CHECK(strcmp(cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(test,"result")),"HELD_AFTER_ZERO")==0);
    cJSON_Delete(message);
    stop_complete();
}
static void adapter_partial_case(void)
{
    adapter_begin();
    expect(wire(2,"crawl_test","run","{\"cycles\":3,\"duration_s\":0,\"forward_m_s\":0.0015,\"yaw_rate_rad_s\":0}").c_str(),"LOCO_OK",1);control();
    for(int n=0;n<20000 && state().crawl.phase!=CRAWL_LIFT;n++) control();
    expect(wire(3,"locomotion","set_motion","{\"forward_m_s\":0,\"yaw_rate_rad_s\":0}").c_str(),"LOCO_OK",1);control();
    limited_hold();CHECK(state().crawl.step_count==1);
    expect(wire(4,"system","heartbeat").c_str(),"COMM_OK",1);control();
    expect(wire(5,"crawl_test","run","{\"cycles\":1,\"duration_s\":0,\"forward_m_s\":0.0015,\"yaw_rate_rad_s\":0}").c_str(),"LOCO_OK",1);control();
    limited_hold();CHECK(state().crawl.step_count==5); //Four NEW steps, even from a partial cycle.
    stop_complete();
}
int main(int argc,char **argv)
{
    CHECK(argc>=2);std::string mode=argv[1];
    if(mode=="cycles") cycles_case(.0005,0);
    else if(mode=="backward") cycles_case(-.0005,0);
    else if(mode=="turn") cycles_case(0,.001);
    else if(mode=="combined") cycles_case(.0003,.001);
    else if(mode=="pause") pause_case();
    else if(mode=="fault") fault_case();
    else if(mode=="commands") commands_case();
    else if(mode=="margin") margin_case();
    else if(mode=="adapter") adapter_case(argc>2 ? argv[2] : "");
    else if(mode=="adapter_zero") adapter_zero_case();
    else if(mode=="adapter_partial") adapter_partial_case();
    else if(mode=="preset") {locomotion_settings_prepare(&config,&ROBOT_SERVO_CONFIGURATION);cycles_case(config.crawl.default_forward_m_s,0);}
    else if(mode=="stop") {CHECK(argc==3);stop_phase_case(std::atoi(argv[2]));}
    else return 2;
    std::printf("AI crawl %s PASS: %d checks\n",argv[1],checks);return 0;
}
