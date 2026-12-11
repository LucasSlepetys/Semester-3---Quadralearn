/*
 * AI VALIDATION ONLY: compare crawl timing, reach and limits using real robot geometry.
 * Sensor/output mocks do not model loaded servo speed, friction, contact or balance.
 * This executable never connects to or uploads to the robot.
 */
#define AI_TEST_ATTITUDE 1
#define AI_TEST_USER_ATTITUDE 1
#define main previous_preparation_main
#include "ai_preparation_test.cpp"
#undef main
#include "internal/crawl_controller.h"
static void control(void)
{
    imu.roll.quality=imu.pitch.quality=imu.gyro.quality=MEASUREMENT_VALID;
    imu.roll.sampled_at_us=imu.pitch.sampled_at_us=imu.gyro.sampled_at_us=now_us+1000;
    imu.reference_epoch=1;tick(1000);
    CHECK(instruction.action!=OUTPUT_DISABLE_PWM);
}
int main(int argc,char **argv)
{
    CHECK(argc==6 || argc==7);
    double height=atof(argv[1])*.001,margin=atof(argv[2])*.001,factor=atof(argv[3]);
    double cap=atof(argv[4])*acos(-1.)/180,lift=atof(argv[5])*.001;
    setup();config.initial_posture.height_m=height;config.support.margin_m=margin;
    //Compare against the recorded 24 s / 36 mm cycle, regardless of selected default.
    double ratio=factor/(24.0/config.crawl.cycle_s);
    config.support.swing_lift_m=lift;config.crawl.cycle_s/=ratio;
    config.crawl.default_forward_m_s*=ratio;config.support.shift_speed_m_s*=ratio;
    config.support.foot_speed_m_s*=ratio;config.support.minimum_motion_s/=ratio;
    config.support.shift_hold_s/=ratio;config.crawl.body_yaw_speed_rad_s*=ratio;
    config.crawl.velocity_ramp_m_s2*=ratio*ratio;config.max_joint_speed_rad_s=cap;
    double stride=argc==7 ? atof(argv[6])*.001 : .036;
    config.crawl.default_forward_m_s=stride/config.crawl.cycle_s;
    config.crawl.max_stride_m=fmax(config.crawl.max_stride_m,fabs(stride));
    control();RequestContext init=request();CHECK(locomotion_set_posture(&init,&config.initial_posture).accepted);prepare();
    for(int n=0;n<20000 && state().state==STATE_PREPARING;n++) control();
    RequestContext r=request();CHECK(locomotion_confirm_on_floor(&r).accepted);control();
    MotionCommand motion={config.crawl.default_forward_m_s,0};r=request();
    CHECK(locomotion_set_motion(&r,&motion).accepted);r=request();
    RequestResult accepted=locomotion_start(&r);
    uint64_t began=now_us;double first=0,headroom=INFINITY,peak_rate=0;
    unsigned target_batches=0,slowed=0;uint64_t output_at=now_us;
    double times[16]={};LocomotionStatus previous=state();
    for(int n=0;accepted.accepted && n<300000;n++) {
        ServoOutputReport old=output;control();LocomotionStatus s=state();
        if(previous.crawl.phase>=0 && previous.crawl.phase<16) times[previous.crawl.phase]+=.001;
        if(s.state==STATE_FAULT_HOLD || s.state==STATE_FAULT_STOPPING) break;
        headroom=fmin(headroom,s.crawl.joint_headroom_rad);
        if(instruction.action==OUTPUT_SET_TARGETS) {
            for(int l=0;l<4;l++)for(int j=0;j<3;j++)
                peak_rate=fmax(peak_rate,fabs(output.commanded[l][j].q_rad-old.commanded[l][j].q_rad)/((now_us-output_at)*1e-6));
            output_at=now_us;++target_batches;
            if(s.attitude.limit_flags[0]&ATTITUDE_JOINT_RATE_LIMIT)++slowed;
        }
        if(s.crawl.cycle_count==1 && first==0) first=(now_us-began)*1e-6;
        if(s.crawl.cycle_count>=3) break;
        previous=s;
    }
    LocomotionStatus s=state();LocoCode code=accepted.accepted ? (s.last_fault.valid ? s.last_fault.code : LOCO_OK) : accepted.code;
    CHECK(peak_rate<=cap+1e-8);
    if(argc==7) { /* Exploratory stride sweep: report infeasible paths as results. */ }
    else if(height>=.159 && margin>=.029) {
        CHECK(code==LOCO_UNREACHABLE_TARGET && s.crawl.step_count==3);
    } else {
        CHECK(code==LOCO_OK && s.crawl.step_count==12 && headroom>0);
        CHECK(fabs(s.crawl.reference_xy_W_m[0]-.108)<1e-8);
        if(factor>=6) CHECK(first<5.0);
        if(factor>=8) CHECK(first<4.2);
        if(factor>=10) CHECK(first<3.8);
    }
    std::printf("{\"height_mm\":%.1f,\"margin_mm\":%.1f,\"factor\":%.1f,\"joint_cap_deg_s\":%.1f,\"lift_mm\":%.1f,\"code\":\"%s\",\"steps\":%u,\"first_cycle_s\":%.3f,\"three_cycles_s\":%.3f,\"headroom_deg\":%.2f,\"peak_joint_deg_s\":%.2f,\"rate_limited_fraction\":%.3f,\"phase_seconds\":[",
       height*1000,margin*1000,factor,cap*180/acos(-1.),lift*1000,locomotion_protocol_code_name(code),
       s.crawl.step_count,first,(now_us-began)*1e-6,headroom*180/acos(-1.),peak_rate*180/acos(-1.),target_batches ? double(slowed)/target_batches : 0);
    for(int n=0;n<16;n++)std::printf("%s%.3f",n ? "," : "",times[n]);
    std::printf("],\"travel_mm\":%.3f,\"average_planned_mm_s\":%.3f}\n",
        s.crawl.reference_xy_W_m[0]*1000,s.crawl.reference_xy_W_m[0]*1e9/(now_us-began));return 0;
}
