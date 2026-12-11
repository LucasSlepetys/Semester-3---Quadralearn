/*
 * AI VALIDATION ONLY: grounded PID, planted-foot geometry and fault recovery.
 * Real installed geometry/limits; sensor samples and output acknowledgements are fake.
 * No serial port or hardware is opened. These checks do not prove physical balance.
 */
#define AI_TEST_ATTITUDE 1
#define main previous_preparation_main
#include "ai_preparation_test.cpp"
#undef main
#include "internal/attitude_correction.h"

static void sample_at(uint64_t time)
{
    imu.roll.quality=imu.pitch.quality=imu.gyro.quality=MEASUREMENT_VALID;
    imu.roll.sampled_at_us=imu.pitch.sampled_at_us=imu.gyro.sampled_at_us=time;
    if(!imu.reference_epoch) imu.reference_epoch=1;
}
static void control_tick(uint64_t dt=20000)
{ sample_at(now_us+dt);tick(dt); }
static void grounded(int valid=1)
{
    setup();prepare();
    for(int n=0;n<2000 && state().state==STATE_PREPARING;n++) tick();
    CHECK(state().state==STATE_WAITING_FOR_FLOOR && !state().attitude.active);
    if(valid) { sample_at(now_us);tick(0); }
    RequestContext r=request();CHECK(locomotion_confirm_on_floor(&r).accepted);
    CHECK(state().floor_confirmed);
}
static void held_without_resume(void)
{
    int before=instructions;
    for(int n=0;n<20;n++) control_tick();
    CHECK(instructions==before && state().state==STATE_FAULT_HOLD);
    for(int l=0;l<4;l++) for(int j=0;j<3;j++) CHECK(output.channel[l][j]==CHANNEL_ENABLED);
}
static void recover(void)
{
    PostureCommand goal=state().requested_posture;
    RequestContext r=request();CHECK(locomotion_set_posture(&r,&goal).accepted);
    CHECK(state().state==STATE_STANDING);
}
static void check_feet(void)
{
    LocomotionStatus s=state();double R_WB[3][3],b_W[3]={0,0,s.planned_posture.height_m};
    CHECK(body_rotation_matrix(0,s.planned_posture.pitch_rad,s.planned_posture.roll_rad,R_WB)==KINEMATICS_OK);
    for(int l=0;l<4;l++) {
        double c_B[3],c_W[3],q[3];
        //Use the last ACK's pose; the newly issued candidate is not committed yet.
        JointAngles applied;
        CHECK(standing_calculate_targets(&config,&s.planned_posture,&applied).accepted);
        for(int j=0;j<3;j++) q[j]=applied.q_rad[l][j];
        CHECK(leg_foot_position(&config.geometry->leg[l],q,c_B));
        CHECK(point_body_to_world(c_B,b_W,R_WB,c_W)==KINEMATICS_OK);
        CHECK(fabs(c_W[0]-config.nominal_foot_xy_m[l][0])<1e-8);
        CHECK(fabs(c_W[1]-config.nominal_foot_xy_m[l][1])<1e-8);
        CHECK(fabs(c_W[2]-config.geometry->leg[l].ball_radius_m)<1e-8);
    }
}
static void math_pid(void)
{
    setup();AttitudeCorrectionSettings c=config.attitude;
    CHECK(c.ki_per_s[0]==0 && c.ki_per_s[1]==0);
    c.max_rate_rad_s[0]=c.max_rate_rad_s[1]=100;
    c.max_correction_rad[0]=c.max_correction_rad[1]=1;
    sample_at(now_us);imu.roll.value_rad=.2;imu.pitch.value_rad=-.3;
    imu.gyro.xyz_rad_s[0]=.1;imu.gyro.xyz_rad_s[1]=-.2;imu.gyro.xyz_rad_s[2]=.3;
    AttitudeCorrection a;attitude_correction_initialize(&a,now_us);
    PostureCommand ref={.1608,.1,-.05},pose;double rate[3]={0,.03,.04};
    attitude_correction_update(&a,&c,&ref,rate,&imu,now_us+20000,1,&pose);
    double roll_rate=.1+sin(.2)*tan(-.3)*(-.2)+cos(.2)*tan(-.3)*.3;
    double pitch_rate=cos(.2)*(-.2)-sin(.2)*.3;
    CHECK(fabs(a.p[0]-c.kp[0]*(-.1))<1e-12);
    CHECK(fabs(a.p[1]-c.kp[1]*(.25))<1e-12);
    CHECK(fabs(a.d[0]-c.kd_s[0]*(.03-roll_rate))<1e-12);
    CHECK(fabs(a.d[1]-c.kd_s[1]*(.04-pitch_rate))<1e-12);
    CHECK(fabs(pose.roll_rad-ref.roll_rad-a.p[0]-a.d[0])<1e-12);
    for(int n=1;n<100;n++) attitude_correction_update(&a,&c,&ref,rate,&imu,now_us+(n+1)*20000,1,&pose);
    CHECK(a.integral[0]==0 && a.integral[1]==0);
    CHECK(fabs(pose.roll_rad-ref.roll_rad-a.p[0]-a.d[0])<1e-12); //No accumulation of the applied offset.
    c=config.attitude;attitude_correction_initialize(&a,now_us);
    imu.roll.value_rad=-1;imu.pitch.value_rad=0;memset(imu.gyro.xyz_rad_s,0,sizeof(imu.gyro.xyz_rad_s));
    ref.roll_rad=ref.pitch_rad=0;memset(rate,0,sizeof(rate));
    attitude_correction_update(&a,&c,&ref,rate,&imu,now_us+20000,1,&pose);
    CHECK(fabs(a.correction[0]-c.max_rate_rad_s[0]*.02)<1e-12);
    CHECK(a.limit_flags[0]&ATTITUDE_ANGLE_LIMIT);CHECK(a.limit_flags[0]&ATTITUDE_RATE_LIMIT);
    c.ki_per_s[0]=1;
    for(int n=1;n<100;n++) attitude_correction_update(&a,&c,&ref,rate,&imu,now_us+(n+1)*20000,1,&pose);
    CHECK(a.integral[0]==0);CHECK(fabs(a.correction[0]-c.max_correction_rad[0])<1e-12);
    c.kp[0]=c.kd_s[0]=0;c.max_rate_rad_s[0]=100;
    attitude_correction_initialize(&a,now_us);imu.roll.value_rad=-.1;
    for(int n=0;n<100;n++) attitude_correction_update(&a,&c,&ref,rate,&imu,now_us+(n+1)*20000,1,&pose);
    CHECK(fabs(a.integral[0]-c.max_integral_rad[0])<1e-12);
    double old=a.integral[0];imu.roll.value_rad=.1;
    attitude_correction_update(&a,&c,&ref,rate,&imu,now_us+2020000,1,&pose);
    CHECK(a.integral[0]<old); //Stored I can unwind.
    c.ki_per_s[0]=0;
    attitude_correction_update(&a,&c,&ref,rate,&imu,now_us+2040000,1,&pose);
    CHECK(a.integral[0]==0);
    c.kp[0]=NAN;CHECK(!attitude_correction_settings_valid(&c));
}
static void validate_inputs(void)
{
    setup();sample_at(now_us);ImuProblemDetails d;uint32_t epoch=1;
    CHECK(attitude_correction_check(&config.attitude,&imu,now_us,&epoch,&d)==LOCO_OK);
    imu.gyro.sampled_at_us=now_us-config.attitude.max_imu_age_us-1;
    CHECK(attitude_correction_check(&config.attitude,&imu,now_us,&epoch,&d)==LOCO_IMU_STALE);
    CHECK(d.stream==IMU_STREAM_GYRO && d.cause==IMU_CAUSE_STALE);
    sample_at(now_us);imu.pitch.sampled_at_us=now_us+1;
    CHECK(attitude_correction_check(&config.attitude,&imu,now_us,&epoch,&d)==LOCO_IMU_INVALID);
    CHECK(d.cause==IMU_CAUSE_FUTURE_TIME && d.stream==IMU_STREAM_PITCH);
    sample_at(now_us);imu.roll.value_rad=NAN;
    CHECK(attitude_correction_check(&config.attitude,&imu,now_us,&epoch,&d)==LOCO_IMU_INVALID);
    CHECK(d.cause==IMU_CAUSE_NONFINITE);
    imu.roll.value_rad=0;imu.pitch.value_rad=acos(-1.0)/2;
    CHECK(attitude_correction_check(&config.attitude,&imu,now_us,&epoch,&d)==LOCO_IMU_INVALID);
    CHECK(d.cause==IMU_CAUSE_EULER_SINGULARITY);
    imu.pitch.value_rad=0;imu.reference_epoch=2;
    CHECK(attitude_correction_check(&config.attitude,&imu,now_us,&epoch,&d)==LOCO_IMU_INVALID);
    CHECK(d.cause==IMU_CAUSE_REFERENCE_CHANGED);
    CHECK(attitude_correction_check(&config.attitude,&imu,now_us,NULL,&d)==LOCO_OK);
    imu.roll.quality=MEASUREMENT_READ_ERROR;
    CHECK(attitude_correction_check(&config.attitude,&imu,now_us,NULL,&d)==LOCO_IMU_INVALID);
    CHECK(d.cause==IMU_CAUSE_INVALID);
}
static void continuous_case(void)
{
    grounded();CHECK(state().attitude.active);
    imu.roll.value_rad=.04;imu.pitch.value_rad=-.03;
    PostureCommand goal=config.initial_posture;goal.height_m+=.005;goal.roll_rad=.04;goal.pitch_rad=-.02;
    RequestContext r=request();CHECK(locomotion_set_posture(&r,&goal).accepted);
    int limited=0;
    for(int n=0;n<300;n++) {
        ServoOutputReport old=output;control_tick();
        CHECK(state().state==STATE_STANDING);CHECK(state().attitude.active);
        if(instruction.action==OUTPUT_SET_TARGETS) for(int l=0;l<4;l++) for(int j=0;j<3;j++)
            CHECK(fabs(instruction.targets.q_rad[l][j]-old.commanded[l][j].q_rad)<=config.max_joint_speed_rad_s*.02+1e-11);
        CHECK(state().attitude.i_rad[0]==0 && state().attitude.i_rad[1]==0);
        if(n==3) CHECK(state().attitude.reference_posture.roll_rad<goal.roll_rad/2);
        if(state().attitude.limited) limited++;
        check_feet();
    }
    CHECK(limited>0);CHECK(state().command[CMD_SET_POSTURE].latest.result==OP_COMPLETED);
    CHECK(fabs(state().attitude.reference_posture.roll_rad-goal.roll_rad)<1e-12);
    //A stationary reference still responds; normal Stop also keeps correcting.
    double before=state().attitude.correction_rad[0];imu.roll.value_rad=-.04;
    r=request();CHECK(locomotion_stop(&r).accepted);
    for(int n=0;n<30;n++) control_tick();
    CHECK(state().attitude.correction_rad[0]>before+.01 && !state().start_active);
    CHECK(state().requested_posture.roll_rad==goal.roll_rad);
    //Feedback is warning-only after the initial capture.
    feedback.joint[0][0].quality=MEASUREMENT_READ_ERROR;control_tick();
    CHECK(state().problem[LOCO_FEEDBACK_INVALID].severity==SEVERITY_WARNING);
    CHECK(state().state==STATE_STANDING);disable();CHECK(!state().attitude.active);
}
static void stale_case(const char *fixture)
{
    grounded();imu.roll.value_rad=-.08;
    PostureCommand goal=config.initial_posture;goal.height_m+=.008;goal.roll_rad=.03;
    RequestContext r=request();CHECK(locomotion_set_posture(&r,&goal).accepted);
    for(int n=0;n<25;n++) control_tick();
    //A batch was applied but not ACK'd to Locomotion yet; stale detection must commit it first.
    JointAngles last;for(int l=0;l<4;l++) for(int j=0;j<3;j++) last.q_rad[l][j]=output.commanded[l][j].q_rad;
    imu.gyro.sampled_at_us=now_us-config.attitude.max_imu_age_us;
    int count=instructions;tick();
    CHECK(state().state==STATE_FAULT_HOLD && state().attitude.recovery_required);
    CHECK(state().last_fault.code==LOCO_IMU_STALE && state().last_fault.details.imu.stream==IMU_STREAM_GYRO);
    CHECK(state().command[CMD_SET_POSTURE].latest.result==OP_FAILED);
    CHECK(instructions==count);
    JointAngles q;PostureCommand held=state().planned_posture;
    CHECK(standing_calculate_targets(&config,&held,&q).accepted);
    for(int l=0;l<4;l++) for(int j=0;j<3;j++) CHECK(fabs(q.q_rad[l][j]-last.q_rad[l][j])<1e-10);
    double offset=state().attitude.correction_rad[0];CHECK(offset>0);
    r=request();CHECK(!locomotion_set_posture(&r,&goal).accepted);
    if(fixture && *fixture) {
        RequestResult result={};result.accepted=true;result.leg=LEG_NONE;result.joint=JOINT_NONE;
        cJSON *message=locomotion_protocol_write_reply(&result,1);
        char buffer[COMMUNICATION_TX_CAPACITY];CHECK(cJSON_PrintPreallocated(message,buffer,sizeof(buffer)-1,0));
        std::ofstream f(fixture);f<<buffer;cJSON_Delete(message);
        printf("Fault status bytes: %zu (TX capacity %d)\n",strlen(buffer),COMMUNICATION_TX_CAPACITY);
    }
    held_without_resume();CHECK(state().planned_posture.roll_rad==held.roll_rad);
    recover();CHECK(state().attitude.correction_rad[0]==offset); //No zeroing at recovery.
    control_tick();control_tick();control_tick();
    CHECK(state().state==STATE_STANDING && !state().attitude.recovery_required);
    CHECK(fabs(state().attitude.correction_rad[0]-offset)<=config.attitude.max_rate_rad_s[0]*.04+1e-12);
    CHECK(state().last_fault.valid && state().last_fault.code==LOCO_IMU_STALE);
    //An unrelated fault cannot be bypassed using the recovery command.
    output.progress=OUTPUT_FAILED;control_tick();r=request();
    CHECK(!locomotion_set_posture(&r,&goal).accepted);
    CHECK(state().problem[LOCO_OUTPUT_ERROR].active);
}
static void invalid_case(void)
{
    grounded(0);CHECK(state().state==STATE_FAULT_HOLD);
    CHECK(state().last_fault.details.imu.cause==IMU_CAUSE_UNAVAILABLE);
    held_without_resume();recover();control_tick();control_tick();
    imu.reference_epoch++;control_tick();
    CHECK(state().state==STATE_FAULT_HOLD && state().last_fault.details.imu.cause==IMU_CAUSE_REFERENCE_CHANGED);
    held_without_resume();recover();control_tick();control_tick();
    imu.roll.quality=MEASUREMENT_INVALID_VALUE;tick();
    CHECK(state().state==STATE_FAULT_HOLD && state().last_fault.code==LOCO_IMU_INVALID);
    held_without_resume();recover();control_tick();control_tick();
    imu.pitch.sampled_at_us=now_us+100000;tick();
    CHECK(state().last_fault.details.imu.cause==IMU_CAUSE_FUTURE_TIME);
    CHECK(instruction.action==OUTPUT_NO_CHANGE);
}
static void link_timing_case(void)
{
    grounded();for(int n=0;n<5;n++) control_tick();
    CHECK(state().command[CMD_SET_POSTURE].latest.result==OP_NONE);
    locomotion_notify_control_loss(now_us);control_tick();
    CHECK(state().state==STATE_FAULT_HOLD && state().last_fault.code==LOCO_CONTROL_LINK_LOST);
    held_without_resume();recover();control_tick();control_tick();
    control_tick(config.max_update_gap_us+1);
    CHECK(state().last_fault.code==LOCO_TIMING_ERROR && state().state==STATE_FAULT_HOLD);
    RequestContext r=request();CHECK(!locomotion_set_posture(&r,&config.initial_posture).accepted);
}
static void rates_and_limits(void)
{
    grounded();config.max_joint_speed_rad_s=.015;
    imu.roll.value_rad=-.1;PostureCommand goal=config.initial_posture;goal.pitch_rad=.04;
    RequestContext r=request();CHECK(locomotion_set_posture(&r,&goal).accepted);
    bool limited=false;
    for(int n=0;n<120;n++) {
        ServoOutputReport old=output;control_tick();CHECK(state().state==STATE_STANDING);
        for(int l=0;l<4;l++) for(int j=0;j<3;j++)
            CHECK(fabs(output.commanded[l][j].q_rad-old.commanded[l][j].q_rad)<=.015*.02+1e-11);
        if(state().attitude.limit_flags[0]&ATTITUDE_JOINT_RATE_LIMIT) limited=true;
    }
    CHECK(limited);
    //Force an invalid complete candidate; no per-joint clipping and no disable.
    installed.joint[0][0].limits.joint_min_rad=1;
    installed.joint[0][0].limits.joint_max_rad=2;
    int count=instructions;control_tick();
    CHECK(state().state==STATE_FAULT_HOLD && state().last_fault.code==LOCO_JOINT_LIMIT);
    CHECK(instructions==count && instruction.action==OUTPUT_NO_CHANGE);
}
static void corrected_limit_case(void)
{
    grounded();JointAngles base,tilted;
    PostureCommand goal=config.initial_posture;goal.roll_rad+=.001;
    CHECK(standing_calculate_targets(&config,&config.initial_posture,&base).accepted);
    CHECK(standing_calculate_targets(&config,&goal,&tilted).accepted);
    double q0=base.q_rad[0][0],q1=tilted.q_rad[0][0],bound=(q0+q1)/2;
    CHECK(fabs(q1-q0)>1e-8);
    if(q1>q0) installed.joint[0][0].limits.joint_max_rad=bound;
    else installed.joint[0][0].limits.joint_min_rad=bound;
    CHECK(standing_calculate_targets(&config,&config.initial_posture,&base).accepted);
    imu.roll.value_rad=-.1;int count=instructions;control_tick();
    CHECK(state().state==STATE_FAULT_HOLD && state().last_fault.code==LOCO_JOINT_LIMIT);
    CHECK(state().last_fault.details.affected_joint[0][0]);
    CHECK(instructions==count && instruction.action==OUTPUT_NO_CHANGE);
}
int main(int argc,char **argv)
{
    const char *name=argc>1 ? argv[1] : "math";
    if(strcmp(name,"math")==0) math_pid();
    else if(strcmp(name,"inputs")==0) validate_inputs();
    else if(strcmp(name,"continuous")==0) continuous_case();
    else if(strcmp(name,"stale")==0) stale_case(argc>2 ? argv[2] : "");
    else if(strcmp(name,"invalid")==0) invalid_case();
    else if(strcmp(name,"link_timing")==0) link_timing_case();
    else if(strcmp(name,"corrected_limits")==0) corrected_limit_case();
    else rates_and_limits();
    printf("Attitude %s: %d software checks passed; no physical robot.\n",name,checks);
}
