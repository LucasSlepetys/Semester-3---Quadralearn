/*
 * AI VALIDATION ONLY: actual geometry, installed limits and simulated sensors/output.
 * Checks support paths, fixed height, output acknowledgement and explicit recovery.
 * UART and PWM are mocked; passing does not establish real contact or balance.
 */
#define AI_TEST_ATTITUDE 1
#define AI_TEST_USER_ATTITUDE 1
#define main previous_preparation_main
#include "ai_preparation_test.cpp"
#undef main
#include "locomotion_trial.h"
#include "internal/support_shift.h"
#include "internal/support_step.h"
#include "internal/crawl_plan.h"
#include "../../src/bench/support_step/support_step_app.h"
#include "../../src/bench/support_step/support_step_settings.h"

static SupportTrialStatus trial_state(void) { SupportTrialStatus s;locomotion_trial_get_status(&s);return s; }
static void control(uint64_t dt=2000,int ack=1)
{
    imu.roll.quality=imu.pitch.quality=imu.gyro.quality=MEASUREMENT_VALID;
    imu.roll.sampled_at_us=imu.pitch.sampled_at_us=imu.gyro.sampled_at_us=now_us+dt;
    imu.reference_epoch=1;tick(dt,ack);
}
static void grounded_trial(void)
{
    setup();support_step_app_initialize(&config);prepare();
    for(int n=0;n<2000 && state().state==STATE_PREPARING;n++) tick();
    CHECK(state().state==STATE_WAITING_FOR_FLOOR);control(0);
    RequestContext r=request();CHECK(locomotion_confirm_on_floor(&r).accepted);
    CHECK(state().attitude.active);control();
}
static void diagnostic(const RequestResult &r)
{
    std::printf("%s leg=%d joint=%d q=%.2f limits=%.2f..%.2f\n",locomotion_protocol_code_name(r.code),
        r.leg,r.joint,r.angle_rad*180/acos(-1.),r.minimum_rad*180/acos(-1.),r.maximum_rad*180/acos(-1.));
}
static void complete(void)
{
    for(int n=0;n<40000 && trial_state().busy;n++) {
        ServoOutputReport previous=output;control();
        CHECK(instruction.action!=OUTPUT_DISABLE_PWM);
        if(instruction.action==OUTPUT_SET_TARGETS) for(int l=0;l<4;l++) for(int j=0;j<3;j++)
            CHECK(fabs(instruction.targets.q_rad[l][j]-previous.commanded[l][j].q_rad)<=config.max_joint_speed_rad_s*.020001+1e-10);
    }
    SupportTrialStatus s=trial_state();if(s.result!=OP_COMPLETED) diagnostic(s.last_result);
    CHECK(!s.busy && !s.paused && s.result==OP_COMPLETED);
}
static void geometry_case(void)
{
    setup();double feet[4][3]={{.1,.1,0},{.1,-.1,0},{-.1,.1,0},{-.1,-.1,0}},g[]={0,0,.2},m;
    CHECK(support_margin(feet,15,g,&m)==LOCO_OK && fabs(m-.1)<1e-12);
    for(int l=0;l<4;l++) CHECK(support_margin(feet,15u^(1u<<l),g,&m)==LOCO_OK && fabs(m)<1e-12);
    g[0]=g[1]=-.02;CHECK(support_margin(feet,14,g,&m)==LOCO_OK && m>0);
    g[0]=g[1]=.02;CHECK(support_margin(feet,14,g,&m)==LOCO_OK && m<0);
    CHECK(support_margin(feet,3,g,&m)==LOCO_SUPPORT_GEOMETRY);
    for(int l=0;l<4;l++) {
        double actual[4][3]={};for(int k=0;k<4;k++) for(int j=0;j<2;j++) actual[k][j]=config.nominal_foot_xy_m[k][j];
        double xy[]={0,0},correction[]={0,0};SupportStepMotion motion;
        RequestResult r=support_step_begin(&config,&config.support,&SUPPORT_STEP_TIMING,(LegId)l,SUPPORT_SMALL_STEP,
            &config.initial_posture,xy,0,actual,correction,&motion);CHECK(r.accepted);
        SupportStepPreview preview;support_step_preview_begin(&SUPPORT_STEP_TIMING,correction,&preview);bool done=false;
        while(!done) { r=support_step_preview_next(&config,&motion,&preview,&done);if(!r.accepted) diagnostic(r);CHECK(r.accepted); }
        std::printf("%d target body mm %.2f %.2f; joint headroom %.2f deg; %.2f s\n",l,
            motion.shift.body_target_W_m[0]*1000,motion.shift.body_target_W_m[1]*1000,preview.min_headroom_rad*180/acos(-1.),support_step_duration(&motion));
        for(int k=0;k<=2000;k++) {
            SupportStepPose pose;support_step_sample(&motion,support_step_duration(&motion)*k/2000,&pose);
            JointAngles q;r=support_step_check(&config,&motion,&pose,&config.initial_posture,&q,NULL,NULL);CHECK(r.accepted);
            double R_WB[3][3],b_W[]={pose.body_xy_W_m[0],pose.body_xy_W_m[1],config.initial_posture.height_m};
            CHECK(body_rotation_matrix(0,0,0,R_WB)==KINEMATICS_OK);
            for(int leg=0;leg<4;leg++) {
                double f_B[3],f_W[3];CHECK(leg_foot_position(&ROBOT_GEOMETRY.leg[leg],q.q_rad[leg],f_B));
                CHECK(point_body_to_world(f_B,b_W,R_WB,f_W)==KINEMATICS_OK);
                for(int j=0;j<3;j++) CHECK(fabs(f_W[j]-pose.foot_bottom_W_m[leg][j]-(j==2 ? ROBOT_GEOMETRY.leg[leg].ball_radius_m : 0))<1e-8);
                if(leg!=l) for(int j=0;j<3;j++) CHECK(pose.foot_bottom_W_m[leg][j]==actual[leg][j]);
            }
        }
        SupportStepPose end;support_step_sample(&motion,support_step_duration(&motion),&end);
        CHECK(end.support_mask==15 && end.phase==SUPPORT_COMPLETE);
    }
}
static void sequence_case(void)
{
    grounded_trial();
    for(int l=0;l<4;l++) {
        SupportTrialStatus before=trial_state();RequestContext r=request();
        CHECK(locomotion_trial_begin(&r,(LegId)l,SUPPORT_LIFT_ONLY,false).accepted);complete();
        SupportTrialStatus checked=trial_state();CHECK(checked.preview_only);
        CHECK(memcmp(before.body_origin_W_m,checked.body_origin_W_m,sizeof(before.body_origin_W_m))==0);
        r=request();CHECK(locomotion_trial_begin(&r,(LegId)l,SUPPORT_LIFT_ONLY,true).accepted);
        CHECK(locomotion_set_posture(&r,&config.initial_posture).code==LOCO_TRIAL_BUSY);
        complete();CHECK(state().state==STATE_STANDING && state().attitude.active);
        CHECK(state().leg[l].transition_count==2);
        SupportTrialStatus s=trial_state();CHECK(s.body_origin_W_m[2]==config.initial_posture.height_m && s.all_feet_down);
        double bx=s.body_origin_W_m[0],by=s.body_origin_W_m[1];
        r=request();CHECK(locomotion_trial_begin(&r,(LegId)l,SUPPORT_LIFT_ONLY,true).accepted);complete();
        s=trial_state();CHECK(fabs(s.body_origin_W_m[0]-bx)<1e-10 && fabs(s.body_origin_W_m[1]-by)<1e-10);
    }
    //Height adjustment remains usable after a completed shifted hold.
    RequestContext r=request();PostureCommand p=config.initial_posture;p.height_m-=.003;
    CHECK(locomotion_set_posture(&r,&p).accepted);
    for(int n=0;n<5000;n++) control();
    CHECK(state().state==STATE_STANDING && fabs(state().attitude.reference_posture.height_m-p.height_m)<1e-12);
}
static void raise_foot(void)
{
    RequestContext r=request();CHECK(locomotion_trial_begin(&r,LEG_FR,SUPPORT_SMALL_STEP,true).accepted);
    for(int n=0;n<30000 && trial_state().phase!=SUPPORT_RAISED_HOLD;n++) control();
    CHECK(trial_state().phase==SUPPORT_RAISED_HOLD && !trial_state().all_feet_down);
}
static void recovery_case(void)
{
    grounded_trial();raise_foot();
    //A fresh failed feedback sample warns, but cannot interrupt this motion.
    feedback.joint[0][0].quality=MEASUREMENT_READ_ERROR;control();
    CHECK(state().state==STATE_SUPPORT_TEST && state().problem[LOCO_FEEDBACK_INVALID].severity==SEVERITY_WARNING);
    locomotion_notify_control_loss(now_us);control();
    CHECK(state().state==STATE_FAULT_HOLD && trial_state().paused);
    ServoOutputReport held=output;int n_before=instructions;
    for(int n=0;n<30;n++) control();
    CHECK(instructions==n_before && memcmp(&held,&output,sizeof(held))==0);
    RequestContext r=request();CHECK(locomotion_set_posture(&r,&config.initial_posture).code==LOCO_TRIAL_BUSY);
    CHECK(locomotion_trial_begin(&r,LEG_FR,SUPPORT_LIFT_ONLY,true).code==LOCO_TRIAL_BUSY);
    CHECK(locomotion_trial_recover_land(&r).accepted);complete();
    SupportTrialStatus s=trial_state();CHECK(s.all_feet_down && s.foot_bottom_W_m[LEG_FR][2]==0);
    CHECK(s.foot_bottom_W_m[LEG_FR][0]==config.nominal_foot_xy_m[LEG_FR][0]); //No remaining forward segment.
    raise_foot();r=request();CHECK(locomotion_trial_stop(&r).accepted);complete();
    CHECK(trial_state().all_feet_down);
    disable();CHECK(!trial_state().paused && !trial_state().busy);
}
static void reject_case(void)
{
    grounded_trial();SupportTrialStatus s=trial_state();RequestContext r=request();
    s.settings.margin_m=.5;CHECK(locomotion_trial_set_settings(&r,&s.settings,&s.timing).accepted);
    CHECK(locomotion_trial_begin(&r,LEG_RR,SUPPORT_LIFT_ONLY,true).accepted);
    for(int n=0;n<3000 && trial_state().busy;n++) control();
    CHECK(trial_state().result==OP_FAILED && trial_state().last_result.code==LOCO_SUPPORT_MARGIN);
    CHECK(state().state==STATE_STANDING && state().attitude.active);
    s.settings=config.support;s.settings.swing_lift_m=.5;r=request();
    CHECK(locomotion_trial_set_settings(&r,&s.settings,&s.timing).accepted);
    CHECK(locomotion_trial_begin(&r,LEG_RR,SUPPORT_LIFT_ONLY,true).accepted);
    for(int n=0;n<5000 && trial_state().busy;n++) control();
    CHECK(trial_state().result==OP_FAILED && state().state==STATE_STANDING);
    CHECK(trial_state().body_origin_W_m[0]==0 && trial_state().body_origin_W_m[1]==0);
    s.settings=config.support;s.settings.shift_speed_m_s=NAN;
    CHECK(!locomotion_trial_set_settings(&r,&s.settings,&s.timing).accepted);
}
static void stale_case(void)
{
    grounded_trial();raise_foot();
    for(int n=0;n<100;n++) { imu.roll.value_rad=.001;control(); }
    CHECK(state().attitude.active && fabs(state().attitude.correction_rad[0])>0);
    CHECK(trial_state().body_origin_W_m[2]==config.initial_posture.height_m);
    imu.roll.sampled_at_us=now_us-config.attitude.max_imu_age_us-1;tick(2000);
    CHECK(state().last_fault.code==LOCO_IMU_STALE && trial_state().paused);
    int before=instructions;for(int n=0;n<50;n++) control();CHECK(instructions==before);
    RequestContext r=request();CHECK(locomotion_trial_recover_land(&r).accepted);
    //Loss while checking recovery cancels it; fresh samples cannot resume it.
    control();locomotion_notify_control_loss(now_us);control();
    CHECK(trial_state().paused && !trial_state().busy);
    before=instructions;for(int n=0;n<50;n++) control();CHECK(instructions==before);
    r=request();CHECK(locomotion_trial_recover_land(&r).accepted);complete();
    CHECK(trial_state().all_feet_down && state().attitude.active);
}
static void tuning_wire_case(void)
{
    grounded_trial();communication_initialize(115200);
    request_router_initialize(&ROBOT_COMMUNICATION_SETTINGS,&config);support_step_app_initialize(&config);
    expect(wire(1,"system","heartbeat").c_str(),"COMM_OK",1);control();
    const char *params="{\"leg\":\"FR\",\"margin_m\":0.005,\"trim_forward_m\":0,\"trim_left_m\":0.0123456789012345,"
        "\"maximum_shift_m\":0.08,\"shift_speed_m_s\":0.015,\"swing_lift_m\":0.025,\"step_forward_m\":0.01,"
        "\"foot_speed_m_s\":0.02,\"com_allowance_m\":0.002,\"correction_reserve_rad\":0.0174532925199433,"
        "\"minimum_motion_s\":2,\"shift_hold_s\":1.5,\"raised_hold_s\":3}";
    expect(wire(2,"support_step","apply_settings",params).c_str(),"LOCO_OK",1);control();
    SupportTrialStatus before=trial_state();CHECK(before.settings.swing_lift_m==.025);
    CHECK(fabs(before.settings.trim_left_m[LEG_FR]-.0123456789012345)<1e-14);
    CHECK(before.settings.trim_left_m[LEG_FL]==0 && before.timing.raised_hold_s==3);
    cJSON *bad=cJSON_Parse(params);cJSON_ReplaceItemInObjectCaseSensitive(bad,"swing_lift_m",cJSON_CreateNumber(1));
    char *text=cJSON_PrintUnformatted(bad);
    expect(wire(3,"support_step","apply_settings",text).c_str(),"LOCO_INVALID_ARGUMENT",0);
    cJSON_free(text);cJSON_Delete(bad);control();
    SupportTrialStatus after=trial_state();CHECK(memcmp(&before.settings,&after.settings,sizeof(before.settings))==0);
    CHECK(state().state==STATE_STANDING && state().attitude.active);
}
//Shared tuning must reach both paths and their wire records, without changing an active walk.
static void shared_settings_case(void)
{
    grounded_trial();communication_initialize(115200);
    request_router_initialize(&ROBOT_COMMUNICATION_SETTINGS,&config);support_step_app_initialize(&config);
    expect(wire(1,"system","heartbeat").c_str(),"COMM_OK",1);control();
    cJSON *reply=exchange(wire(2,"system","get_info").c_str());
    cJSON *info=cJSON_GetObjectItemCaseSensitive(reply,"info");
    cJSON *values=cJSON_GetObjectItemCaseSensitive(info,"settings");
    cJSON *walk=cJSON_GetObjectItemCaseSensitive(info,"crawl_settings");
    const char *names[]={"swing_lift_m","shift_speed_m_s","foot_speed_m_s","minimum_motion_s","shift_hold_s"};
    for(unsigned k=0;k<sizeof(names)/sizeof(*names);k++)
        CHECK(fabs(cJSON_GetObjectItemCaseSensitive(values,names[k])->valuedouble
            -cJSON_GetObjectItemCaseSensitive(walk,names[k])->valuedouble)<1e-6);
    //The published defaults must round-trip through the advertised tuning bounds.
    cJSON *params=cJSON_Duplicate(values,1);cJSON_AddStringToObject(params,"leg","FR");
    cJSON_ReplaceItemInObjectCaseSensitive(params,"trim_forward_m",cJSON_CreateNumber(0));
    cJSON_ReplaceItemInObjectCaseSensitive(params,"trim_left_m",cJSON_CreateNumber(0));
    char *text=cJSON_PrintUnformatted(params);
    expect(wire(3,"support_step","apply_settings",text).c_str(),"LOCO_OK",1);
    cJSON_free(text);cJSON_Delete(params);cJSON_Delete(reply);control();
    SupportTrialStatus t=trial_state();t.settings.margin_m=.024;t.settings.swing_lift_m=.018;
    RequestContext r=request();CHECK(locomotion_trial_set_settings(&r,&t.settings,&t.timing).accepted);
    CHECK(config.support.margin_m==.024 && config.support.swing_lift_m==.018);
    reply=exchange(wire(4,"system","get_info").c_str());
    info=cJSON_GetObjectItemCaseSensitive(reply,"info");walk=cJSON_GetObjectItemCaseSensitive(info,"crawl_settings");
    CHECK(cJSON_GetObjectItemCaseSensitive(walk,"support_margin_m")->valuedouble==.024);
    CHECK(cJSON_GetObjectItemCaseSensitive(walk,"swing_lift_m")->valuedouble==.018);cJSON_Delete(reply);control();
    //The repeating-crawl planner must use the changed lift, not a copied default.
    CrawlPose pose={};pose.support_mask=15;
    for(int l=0;l<4;l++)for(int k=0;k<2;k++)pose.foot_bottom_W_m[l][k]=config.nominal_foot_xy_m[l][k];
    MotionCommand motion={.001,0};CrawlPlan plan;double correction[]={0,0};
    CHECK(crawl_plan_step(&config,&pose,&config.initial_posture,correction,LEG_FR,&motion,false,&plan).accepted);
    CHECK(plan.lift_height_m==.018);
    r=request();CHECK(locomotion_set_motion(&r,&motion).accepted);r=request();CHECK(locomotion_start(&r).accepted);
    t.settings.margin_m=.020;r=request();
    CHECK(locomotion_trial_set_settings(&r,&t.settings,&t.timing).code==LOCO_NOT_ALLOWED);
    CHECK(config.support.margin_m==.024);
}
static void wire_case(const char *fixture)
{
    grounded_trial();request_router_initialize(&ROBOT_COMMUNICATION_SETTINGS,&config);support_step_app_initialize(&config);
    communication_initialize(115200);Serial.capacity=100000;
    const char *commands[]={"{\"version\":1,\"type\":\"request\",\"id\":1,\"module\":\"system\",\"command\":\"get_info\",\"params\":{}}\n",
        "{\"version\":1,\"type\":\"request\",\"id\":2,\"module\":\"system\",\"command\":\"heartbeat\",\"params\":{}}\n",
        "{\"version\":1,\"type\":\"request\",\"id\":3,\"module\":\"support_step\",\"command\":\"run\",\"params\":{\"leg\":\"FR\",\"mode\":\"lift_only\"}}\n"};
    for(unsigned k=0;k<3;k++) { Serial.input+=commands[k];for(int n=0;n<30;n++) { communication_update();request_router_update(now_us);communication_update();control(); } }
    CHECK(trial_state().busy);
    complete();request_router_update(now_us);
    for(int n=0;n<100;n++) communication_update();
    CHECK(Serial.output.find("\"application\":\"support_step\"")!=std::string::npos);
    CHECK(Serial.output.find("\"support_step\":{")!=std::string::npos);
    std::printf("Wire output bytes %zu\n",Serial.output.size());
    if(fixture && fixture[0]) { std::ofstream file(fixture);file<<Serial.output; }
    request_router_initialize(&ROBOT_COMMUNICATION_SETTINGS,&config);
    Serial.input+=commands[2];Serial.output.clear();
    for(int n=0;n<30;n++) { communication_update();request_router_update(now_us);communication_update(); }
    CHECK(Serial.output.find("COMM_UNKNOWN_MODULE")!=std::string::npos);
}
int main(int argc,char **argv)
{
    CHECK(argc>=2);std::string name=argv[1];
    if(name=="geometry") geometry_case();else if(name=="sequence") sequence_case();
    else if(name=="recovery") recovery_case();else if(name=="reject") reject_case();else if(name=="stale") stale_case();
    else if(name=="wire") wire_case(argc>2 ? argv[2] : "");else if(name=="tuning_wire") tuning_wire_case();else if(name=="shared") shared_settings_case();else CHECK(false);
    std::printf("Support %s: %d software checks passed; no physical PWM.\n",name.c_str(),checks);return 0;
}
