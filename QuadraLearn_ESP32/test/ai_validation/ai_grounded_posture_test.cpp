/*
 * AI VALIDATION ONLY: planted-foot geometry, rates, state transitions and JSON.
 * Uses real robot geometry/calibration with fake output acknowledgements.
 * These tests do not establish physical balance, torque, contact or IMU accuracy.
 */
#define main previous_preparation_main
#include "ai_preparation_test.cpp"
#undef main
#include "internal/posture_controller.h"

static void floor_pose(void)
{
    setup();prepare();
    for(int n=0;n<2000 && state().state==STATE_PREPARING;n++) tick();
    CHECK(state().state==STATE_WAITING_FOR_FLOOR);
    RequestContext r=request();CHECK(locomotion_confirm_on_floor(&r).accepted);
    CHECK(state().planned_posture_valid);
}
static void fixed_feet(const PostureController &s)
{
    double R_WB[3][3],b_W[3]={0,0,s.current.height_m};
    CHECK(body_rotation_matrix(0,s.current.pitch_rad,s.current.roll_rad,R_WB)==KINEMATICS_OK);
    for(int l=0;l<4;l++) {
        double c_B[3],c_W[3];
        CHECK(leg_foot_position(&config.geometry->leg[l],s.targets.q_rad[l],c_B));
        CHECK(point_body_to_world(c_B,b_W,R_WB,c_W)==KINEMATICS_OK);
        for(int k=0;k<3;k++) {
            double expected=s.foot_bottom_W_m[l][k]+(k==2 ? config.geometry->leg[l].ball_radius_m : 0);
            CHECK(std::fabs(c_W[k]-expected)<1e-8);
        }
    }
}
static void finish_curve(PostureController &p,int retarget=0)
{
    int n=0;
    for(;n<10000 && p.active;n++) {
        PostureController before=p;JointAngles q;
        uint64_t dt_us=n%3==0 ? 30000 : 20000;double dt=dt_us*1e-6;
        now_us+=dt_us;
        CHECK(posture_controller_update(&p,&config,now_us,&q).accepted);
        CHECK(std::fabs(p.current.height_m-before.current.height_m)<=config.posture_height_speed_m_s*dt+1e-11);
        CHECK(std::fabs(p.current.roll_rad-before.current.roll_rad)<=config.posture_angle_speed_rad_s*dt+1e-11);
        CHECK(std::fabs(p.current.pitch_rad-before.current.pitch_rad)<=config.posture_angle_speed_rad_s*dt+1e-11);
        for(int l=0;l<4;l++) for(int j=0;j<3;j++)
            CHECK(std::fabs(q.q_rad[l][j]-before.targets.q_rad[l][j])<=config.max_joint_speed_rad_s*dt+1e-11);
        fixed_feet(p);
        if(retarget && n==30) {
            PostureCommand goal=config.initial_posture;goal.roll_rad=-0.035;
            PostureCommand current=p.current;double v=p.velocity[1];
            CHECK(posture_controller_set_target(&p,&config,&goal,now_us).accepted);
            CHECK(p.current.height_m==current.height_m && p.current.roll_rad==current.roll_rad && p.velocity[1]==v);
        }
    }
    CHECK(!p.active && n<10000);
    CHECK(p.current.height_m==p.goal.height_m && p.current.roll_rad==p.goal.roll_rad);
    for(int k=0;k<3;k++) CHECK(p.velocity[k]==0);
}
static void geometry_case(void)
{
    setup();PostureController p={};
    CHECK(posture_controller_initialize(&p,&config,&config.initial_posture,now_us).accepted);
    PostureCommand goal=config.initial_posture;goal.height_m+=0.005;goal.roll_rad=0.052;goal.pitch_rad=-0.052;
    CHECK(posture_controller_set_target(&p,&config,&goal,now_us).accepted);
    uint64_t started=now_us;
    finish_curve(p);CHECK(now_us-started>=(uint64_t)(config.posture_min_duration_s*1e6));
    goal=config.initial_posture;goal.height_m-=0.010;goal.roll_rad=0.03;
    CHECK(posture_controller_set_target(&p,&config,&goal,now_us).accepted);finish_curve(p,1);
    //Slower joint caps stretch the common geometric path, preserving every foot.
    config.max_joint_speed_rad_s=0.02;
    goal=config.initial_posture;goal.height_m+=0.010;
    CHECK(posture_controller_set_target(&p,&config,&goal,now_us).accepted);
    started=now_us;double original_duration=p.duration_s;
    finish_curve(p);CHECK((now_us-started)*1e-6>original_duration);
    //Invalid destinations leave the accepted state unchanged.
    PostureController before=p;goal.height_m=1;
    CHECK(!posture_controller_set_target(&p,&config,&goal,now_us).accepted);
    CHECK(memcmp(&p,&before,sizeof(p))==0);
    //A reachable endpoint does not imply a reachable path (one full roll).
    config.max_joint_speed_rad_s=25*3.14159265358979323846/180;
    goal=p.current;goal.roll_rad+=2*3.14159265358979323846;
    CHECK(posture_controller_set_target(&p,&config,&goal,now_us).accepted);
    int rejected=0;
    for(int n=0;n<10000 && p.active;n++) {
        before=p;JointAngles q={};now_us+=20000;
        RequestResult r=posture_controller_update(&p,&config,now_us,&q);
        if(!r.accepted) {
            CHECK(r.code==LOCO_JOINT_LIMIT || r.code==LOCO_UNREACHABLE_TARGET);
            CHECK(memcmp(&p,&before,sizeof(p))==0);rejected=1;break;
        }
    }
    CHECK(rejected);
}
static void recovery_case(void)
{
    floor_pose();PostureCommand goal=config.initial_posture;goal.height_m+=0.005;
    RequestContext r=request();CHECK(locomotion_set_posture(&r,&goal).accepted);
    tick();tick(); //Second tick sends a target; its ACK has not reached Locomotion yet.
    double before=state().planned_posture.height_m;
    CHECK(output.progress==OUTPUT_COMPLETED);
    int count=instructions;
    locomotion_notify_control_loss(now_us);tick();
    CHECK(state().state==STATE_FAULT_HOLD && state().floor_confirmed && state().planned_posture_valid);
    CHECK(state().planned_posture.height_m>before && instructions==count);
    CHECK(state().command[CMD_SET_POSTURE].latest.result==OP_FAILED);
    double held=state().planned_posture.height_m;
    for(int n=0;n<10;n++) tick();
    CHECK(instructions==count && state().planned_posture.height_m==held);
    //Invalid recovery cannot clear the link fault.
    PostureCommand bad=goal;bad.height_m=1;r=request();
    CHECK(!locomotion_set_posture(&r,&bad).accepted);
    CHECK(state().problem[LOCO_CONTROL_LINK_LOST].active);
    r=request();CHECK(locomotion_set_posture(&r,&goal).accepted);
    CHECK(state().state==STATE_STANDING && !state().problem[LOCO_CONTROL_LINK_LOST].active);
    CHECK(state().last_fault.valid && state().planned_posture.height_m==held);
    tick();tick();
    //A new goal supersedes a moving one, including an outstanding output batch.
    uint32_t previous=r.request_id;goal.roll_rad=-0.035;r=request();
    CHECK(locomotion_set_posture(&r,&goal).accepted);
    CHECK(state().command[CMD_SET_POSTURE].last_finished.request_id==previous);
    CHECK(state().command[CMD_SET_POSTURE].last_finished.result==OP_SUPERSEDED);
    feedback.joint[0][1].quality=MEASUREMENT_UNAVAILABLE;
    for(int n=0;n<1000 && state().command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS;n++) tick();
    CHECK(state().command[CMD_SET_POSTURE].latest.result==OP_COMPLETED);
    CHECK(state().problem[LOCO_FEEDBACK_INVALID].severity==SEVERITY_WARNING);
    CHECK(state().planned_posture.height_m==goal.height_m && state().planned_posture.roll_rad==goal.roll_rad);
    //Explicit Disable interrupts the active posture and invalidates the plan.
    goal.height_m-=0.005;r=request();CHECK(locomotion_set_posture(&r,&goal).accepted);
    tick();tick();disable();
    CHECK(state().command[CMD_SET_POSTURE].latest.result==OP_INTERRUPTED);
    CHECK(!state().planned_posture_valid);
}
static void grounded_faults_case(void)
{
    floor_pose();PostureCommand goal=config.initial_posture;goal.height_m+=0.005;
    RequestContext r=request();CHECK(locomotion_set_posture(&r,&goal).accepted);tick();tick();
    int count=instructions;tick(config.max_update_gap_us+1);
    CHECK(state().state==STATE_FAULT_HOLD && state().last_fault.code==LOCO_TIMING_ERROR);
    CHECK(instructions==count);r=request();CHECK(!locomotion_set_posture(&r,&goal).accepted);
    disable();prepare();
    for(int n=0;n<2000 && state().state==STATE_PREPARING;n++) tick();
    r=request();CHECK(locomotion_confirm_on_floor(&r).accepted);
    r=request();CHECK(locomotion_set_posture(&r,&goal).accepted);tick();tick(20000,0);
    output.progress=OUTPUT_FAILED;count=instructions;tick();
    CHECK(state().last_fault.code==LOCO_OUTPUT_ERROR && !state().planned_posture_valid);
    CHECK(instructions==count);r=request();CHECK(!locomotion_set_posture(&r,&goal).accepted);
}
static void grounded_wire_case(void)
{
    floor_pose();communication_initialize(115200);request_router_initialize(&ROBOT_COMMUNICATION_SETTINGS,&config);
    const char *params="{\"height_m\":0.1658,\"roll_rad\":0,\"pitch_rad\":0}";
    expect(wire(1,"locomotion","set_posture",params).c_str(),"LOCO_CONTROL_LINK_LOST",0);tick();
    expect(wire(2,"system","heartbeat").c_str(),"COMM_OK",1);tick();
    expect(wire(3,"locomotion","set_posture",params).c_str(),"LOCO_OK",1);tick();
    cJSON *o=exchange(wire(4,"locomotion","get_status"),4);
    cJSON *s=cJSON_GetObjectItemCaseSensitive(o,"status");
    CHECK(cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(s,"planned_posture_valid")));
    CHECK(cJSON_IsObject(cJSON_GetObjectItemCaseSensitive(s,"planned_posture")));
    cJSON_Delete(o);
    now_us+=ROBOT_COMMUNICATION_SETTINGS.heartbeat_timeout_us+1;
    expect(wire(5,"locomotion","set_posture",params).c_str(),"LOCO_CONTROL_LINK_LOST",0);
    //Explicit Disable remains usable without a heartbeat.
    expect(wire(6,"locomotion","disable_pwm").c_str(),"LOCO_OK",1);tick();tick();
    CHECK(state().state==STATE_DISABLED);
}
int main(int argc,char **argv)
{
    const char *name=argc>1 ? argv[1] : "geometry";
    if(strcmp(name,"geometry")==0) geometry_case();
    else if(strcmp(name,"recovery")==0) recovery_case();
    else if(strcmp(name,"faults")==0) grounded_faults_case();
    else grounded_wire_case();
    printf("Grounded %s: %d software checks passed; no physical robot.\n",name,checks);
}
