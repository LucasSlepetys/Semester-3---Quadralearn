// Production controller, real installed endpoints and UART router; no physical I/O.
// Mock feedback follows the acknowledged output unless the test injects a fault.
#define AI_TEST_ATTITUDE 1
#define AI_TEST_USER_ATTITUDE 1
#define main preparation_test_main
#include "ai_preparation_test.cpp"
#undef main
#include "internal/crawl_controller.h"

static double peak,headroom=1000;
static bool jam=false;
static uint64_t previous_output;
static unsigned pairs_seen;
static bool expect_fault;
static void drive(uint64_t dt=2000,int ack=1)
{
    const LocomotionStatus before=state();
    imu.roll.quality=imu.pitch.quality=imu.gyro.quality=MEASUREMENT_VALID;
    imu.roll.sampled_at_us=imu.pitch.sampled_at_us=imu.gyro.sampled_at_us=now_us+dt;
    imu.reference_epoch=1;
    const ServoOutputReport old=output;
    for (int l=0;l<4;l++) for (int j=0;j<3;j++)
        feedback.joint[l][j].value_rad=old.commanded[l][j].q_rad+((jam && l==1 && j==2) ? 0.6 : 0);
    tick(dt,ack);
    const LocomotionStatus s=state();
    if (!expect_fault && (s.state==STATE_FAULT_HOLD || s.state==STATE_FAULT_STOPPING)) {
        std::fprintf(stderr,"Unexpected %s after %u steps at %.3f, state %d phase %d\n",
            locomotion_protocol_code_name(s.last_fault.code),s.crawl.step_count,now_us*1e-6,
            before.state,before.crawl.phase);
        std::exit(2);
    }
    if (instruction.action==OUTPUT_SET_TARGETS) {
        CHECK(standing_check_targets(&config,&instruction.targets).accepted);
        double rate=0;
        for (int l=0;l<4;l++) for (int j=0;j<3;j++) {
            double q=instruction.targets.q_rad[l][j];
            const ServoJointLimits &lim=config.servos->joint[l][j].limits;
            headroom=fmin(headroom,fmin(q-lim.joint_min_rad,lim.joint_max_rad-q));
            if (previous_output) rate=fmax(rate,fabs(q-old.commanded[l][j].q_rad)*1e6/(now_us-previous_output));
        }
        CHECK(rate<=config.max_joint_speed_rad_s+1e-7);
        if (s.gait==GAIT_TROT && s.start_active) CHECK(rate<=config.trot.joint_rate_rad_s+1e-7);
        peak=fmax(peak,rate);
        previous_output=now_us;
    }
    unsigned swing=0;
    for (int l=0;l<4;l++) {
        if (s.leg[l].phase==PHASE_SWING) swing|=1u<<l;
        else {
            CHECK(fabs(s.crawl.foot_bottom_W_m[l][2])<1e-9);
            if (before.leg[l].phase==PHASE_STANCE && before.floor_confirmed && s.floor_confirmed)
                for (int k=0;k<2;k++)
                    CHECK(fabs(s.crawl.foot_bottom_W_m[l][k]-before.crawl.foot_bottom_W_m[l][k])<1e-9);
        }
    }
    if (s.gait==GAIT_TROT && s.start_active) {
        CHECK(swing==0 || swing==6 || swing==9);
        pairs_seen|=swing;
        CHECK(s.attitude.correction_rad[0]==0 && s.attitude.correction_rad[1]==0);
    }
}
static void motion(double v,double w)
{
    RequestContext r=request();MotionCommand m={v,w};
    CHECK(locomotion_set_motion(&r,&m).accepted);
}
static void boot(bool use_trot)
{
    setup();
    communication_initialize(115200); request_router_initialize(&ROBOT_COMMUNICATION_SETTINGS,&config);
    if (use_trot) {
        expect(wire(1,"locomotion","select_gait","{\"gait\":\"trot\"}").c_str(),"LOCO_OK",1);
        CHECK(state().gait==GAIT_TROT);
        expect(wire(2,"locomotion","select_gait","{\"gait\":\"fly\"}").c_str(),"COMM_BAD_PARAMS",0);
    }
    prepare();
    for (int i=0;i<500 && state().state==STATE_PREPARING;i++) tick();
    CHECK(state().state==STATE_WAITING_FOR_FLOOR); drive();
    RequestContext r=request();
    CHECK(locomotion_confirm_on_floor(&r).accepted);
    drive();
    CHECK(state().ready_for_start);
    r=request(); CHECK(locomotion_start(&r).accepted);
    r=request(); CHECK(!locomotion_select_gait(&r,GAIT_CRAWL).accepted);
}
static void home()
{
    RequestContext r=request();CHECK(locomotion_stop(&r).accepted);
    if (state().state==STATE_STOPPING) {
        r=request(); CHECK(!locomotion_select_gait(&r,GAIT_CRAWL).accepted);
    }
    for (int n=0;n<8000 && state().state==STATE_STOPPING;n++) drive();
    LocomotionStatus s=state();
    CHECK(s.state==STATE_STANDING && !s.start_active && s.crawl.all_feet_down);
    CHECK(s.command[CMD_STOP].latest.result==OP_COMPLETED);
    CrawlPose p={};p.heading_rad=s.crawl.heading_rad;
    memcpy(p.reference_xy_W_m,s.crawl.reference_xy_W_m,sizeof(p.reference_xy_W_m));
    for (int l=0;l<4;l++) {
        double f[3]; crawl_nominal_foot(&config,&p,(LegId)l,f);
        CHECK(hypot(f[0]-s.crawl.foot_bottom_W_m[l][0],f[1]-s.crawl.foot_bottom_W_m[l][1])
            <=config.crawl.nominal_tolerance_m+1e-8);
    }
    r=request();CHECK(locomotion_select_gait(&r,GAIT_CRAWL).accepted);
    CHECK(state().gait==GAIT_CRAWL && state().requested_motion.forward_m_s==0);
}
static void profile(double v,double w,bool use_trot,uint64_t dt)
{
    motion(v,w);
    const uint64_t start=now_us;
    double baseline=0,dist=0;
    unsigned n=0;
    double first_heading=0,actual_time=0;
    double contact[LEG_COUNT][2]={},step[LEG_COUNT]={},lo[LEG_COUNT]={},hi[LEG_COUNT]={};
    const bool pivot=use_trot && v==0 && w!=0;
    for (;n<200000;++n) {
        LocomotionStatus old=state();
        drive(dt);
        LocomotionStatus s=state();
        if (!baseline && s.crawl.cycle_count>=(use_trot ? 4u : 1u)) {
            baseline=now_us*1e-6;first_heading=s.crawl.heading_rad;
            if (pivot) for (int l=0;l<LEG_COUNT;l++) {
                memcpy(contact[l],s.crawl.foot_bottom_W_m[l],sizeof(contact[l]));
                lo[l]=hi[l]=output.commanded[l][JOINT_HIP_ROLL].q_rad;
            }
        } else if (baseline) {
            double dx=s.crawl.reference_xy_W_m[0]-old.crawl.reference_xy_W_m[0];
            double dy=s.crawl.reference_xy_W_m[1]-old.crawl.reference_xy_W_m[1];
            dist+=hypot(dx,dy);
            if (pivot) for (int l=0;l<LEG_COUNT;l++) {
                const double roll=output.commanded[l][JOINT_HIP_ROLL].q_rad;
                lo[l]=fmin(lo[l],roll);hi[l]=fmax(hi[l],roll);
                if (old.leg[l].phase==PHASE_SWING && s.leg[l].phase==PHASE_STANCE) {
                    const double *foot=s.crawl.foot_bottom_W_m[l];
                    step[l]=hypot(foot[0]-contact[l][0],foot[1]-contact[l][1]);
                    memcpy(contact[l],foot,sizeof(contact[l]));
                }
            }
        }
        if (s.crawl.cycle_count>=(use_trot ? 14u : 3u)) {actual_time=now_us*1e-6;break;}
    }
    CHECK(n<200000);
    const LocomotionStatus s=state();
    double elapsed=actual_time-baseline;
    double speed=dist/elapsed, yaw=(s.crawl.heading_rad-first_heading)/elapsed;
    cJSON *json=locomotion_protocol_write_status();
    char buf[COMMUNICATION_TX_CAPACITY];
    CHECK(cJSON_PrintPreallocated(json,buf,sizeof(buf)-160,0));
    cJSON_Delete(json);
    std::printf("%s dt=%llu us req %.3f %.3f, achieved %.4f m/s %.4f rad/s, peak %.2f deg/s, reserve %.2f deg, slow %u waits %u, %zu bytes, time %.2f\n",
        use_trot ? "trot" : "crawl",(unsigned long long)dt,v,w,speed,yaw,peak*180/acos(-1.0),
        headroom*180/acos(-1.0),s.trot_slow_frames,s.trot_wait_frames,strlen(buf),(now_us-start)*1e-6);
    if (use_trot) {
        CHECK(pairs_seen==15);
        CHECK(headroom>=config.trot.min_joint_margin_rad-1e-9);
        // A slow cooperative loop may wait on four contacts during startup.
        CHECK(s.trot_wait_frames<=config.trot.swing_frames+config.trot.overlap_frames+1);
        if (dt==2000 && fabs(v)<=.120 && config.trot.swing_frames==12 && config.trot.lift_m==.007 && v!=0 && w==0) CHECK(speed>=0.98*fabs(v));
        if (pivot && dt==2000) {
            CHECK(dist<1e-8 && yaw/w>=0.98);
            const double cycle=2*(config.trot.swing_frames+config.trot.overlap_frames)
                *config.control_period_us*1e-6;
            for (int l=0;l<LEG_COUNT;l++) {
                const double radius=hypot(contact[l][0]-s.crawl.reference_xy_W_m[0],
                    contact[l][1]-s.crawl.reference_xy_W_m[1]);
                CHECK(fabs(step[l]-2*radius*fabs(sin(w*cycle/2)))<1e-6);
                CHECK(hi[l]>lo[l]);
                std::printf("leg %d: %.1f mm between landings, %.2f deg hip roll travel\n",
                    l,step[l]*1000,(hi[l]-lo[l])*180/acos(-1.0));
            }
        }
        if (fabs(v)==config.trot.forward_m_s && fabs(w)==config.trot.yaw_rad_s && dt==2000) {
            CHECK(fabs(speed/fabs(v)-0.5)<0.01);
            CHECK(fabs(yaw/w-0.5)<0.01);
        }
    }
    home();
}
int main(int argc,char **argv)
{
    CHECK(argc>=2);
    std::string mode=argv[1];
    bool use_trot=mode!="crawl";
    boot(use_trot);
    if (argc>=9 && mode=="profile") {
        config.trot.swing_frames=std::atoi(argv[5]); config.trot.overlap_frames=std::atoi(argv[6]);
        config.trot.lift_m=std::atof(argv[7])*.001;
        config.trot.joint_rate_rad_s=std::atof(argv[8])*acos(-1.0)/180;
    }
    if (mode=="profile" || mode=="crawl") {
        CHECK(argc>=4);profile(atof(argv[2]),atof(argv[3]),use_trot,argc>=5 ? atoi(argv[4]) : 2000);
        return 0;
    }
    double v=config.trot.forward_m_s,w=config.trot.yaw_rad_s;
    if (mode=="turn") {
        CHECK(argc==4);
        profile(atof(argv[2])*v,atof(argv[3])*w,true,2000);
        return 0;
    }
    if (mode=="turnpause") {
        // Releasing and pressing the same turn key must ramp from rest.
        motion(0,w);
        for (int i=0;i<1000;i++) drive();
        motion(0,0);
        for (int i=0;i<250;i++) drive();
        const LocomotionStatus paused=state();
        CHECK(paused.start_active && paused.state==STATE_STANDING && paused.crawl.all_feet_down);
        motion(0,w);
        for (int i=0;i<500 && state().crawl.step_count==paused.crawl.step_count;i++) drive();
        const double half=(config.trot.swing_frames+config.trot.overlap_frames)
            *config.control_period_us*1e-6;
        const double yaw=state().crawl.heading_rad-paused.crawl.heading_rad;
        CHECK(fabs(yaw-half*fmin(w,config.trot.yaw_accel_rad_s2*half))<1e-8);
        home();return 0;
    }
    if (mode=="turnstop") {
        CHECK(argc==4);
        motion(0,atof(argv[2])*w);
        for (int i=0;i<940+atoi(argv[3]);i++) drive();
        home();return 0;
    }
    if (mode=="ack") {
        motion(v,0);
        for (int i=0;i<200 && state().crawl.all_feet_down;i++) drive();
        CHECK(!state().crawl.all_feet_down);
        do { drive(2000,0); } while (instruction.action!=OUTPUT_SET_TARGETS);
        ServoOutputInstruction saved=instruction;
        CrawlStatus frozen=state().crawl;
        for (int i=0;i<8;i++) {
            drive(2000,0);
            CHECK(!memcmp(frozen.foot_bottom_W_m,state().crawl.foot_bottom_W_m,sizeof(frozen.foot_bottom_W_m)));
        }
        instruction=saved;acknowledge();drive();home();return 0;
    }
    if (mode=="unsafe") {
        RequestContext r=request();
        MotionCommand bad={v+0.001,0};
        CHECK(locomotion_set_motion(&r,&bad).code==LOCO_RATE_LIMIT);
        r=request();bad={0,w+0.001};
        CHECK(locomotion_set_motion(&r,&bad).code==LOCO_RATE_LIMIT);
        config.trot.lift_m=.150;
        expect_fault=true;motion(v,0);
        for (int i=0;i<200 && state().state!=STATE_FAULT_HOLD;i++) drive();
        CHECK(state().state==STATE_FAULT_HOLD && state().crawl.all_feet_down);
        CHECK(state().crawl.step_count==0 && !state().start_active);
        return 0;
    }
    if (mode=="retime") config.trot.joint_rate_rad_s=140*acos(-1.0)/180;
    motion(v,0);
    for (int i=0;i<940;i++) drive();
    if (mode=="pause") {
        motion(0,0);for (int i=0;i<250;i++) drive();
        CHECK(state().start_active && state().state==STATE_STANDING && state().crawl.all_feet_down);
        RequestContext r=request();CHECK(!locomotion_select_gait(&r,GAIT_CRAWL).accepted);
        motion(-v,w);for (int i=0;i<1100;i++) drive();
        CHECK(state().crawl.heading_rad>0);
    } else if (mode=="fullturn" || mode=="fullreverse") {
        motion(0,0);
        for (int i=0;i<220;i++) drive();
        double begin=state().crawl.heading_rad;
        double sign=mode=="fullturn" ? 1 : -1;
        motion(0,sign*w);
        uint64_t t=now_us;
        for (int i=0;i<21000 && sign*(state().crawl.heading_rad-begin)<2*acos(-1.0);i++) drive();
        CHECK(sign*(state().crawl.heading_rad-begin)>=2*acos(-1.0));
        std::printf("360 degrees in %.3f s including ramp\n",(now_us-t)*1.e-6);
    } else if (mode=="stress") {
        unsigned rng=1823;
        for (int k=0;k<200;k++) {
            rng=rng*1664525u+1013904223u;
            motion((int(rng%3)-1)*v,(int((rng>>8)%3)-1)*w);
            for (int i=0;i<200;i++) drive(1000+(i*137)%4000);
            if (k%12==11) {
                motion(0,0);
                for (int i=0;i<260;i++) drive();
                CHECK(state().crawl.all_feet_down);
            }
        }
    } else if (mode=="retime") {
        CHECK(state().trot_slow_frames>0);
    } else if (mode=="stop") {
        CHECK(argc>=3);
        for (int i=0;i<atoi(argv[2]);i++) drive();
    } else if (mode=="reverse") {
        for (int k=0;k<10;k++) {
            motion(k%2 ? v : -v,k%3 ? w : -w);
            for (int j=0;j<450;j++) drive();
        }
    } else if (mode=="tilt" || mode=="jam" || mode=="timeout" || mode=="link" || mode=="gap") {
        for (int i=0;i<160 && state().crawl.all_feet_down;i++) drive();
        CHECK(!state().crawl.all_feet_down);
        expect_fault=true;
        LocoCode expected=LOCO_TROT_TILT;
        if (mode=="jam") { jam=true;expected=LOCO_TROT_TRACKING; }
        else if (mode=="timeout") { config.trot.max_run_us=1;expected=LOCO_TROT_DURATION; }
        else if (mode=="link") { locomotion_notify_control_loss(now_us);expected=LOCO_CONTROL_LINK_LOST; }
        else if (mode=="gap") { drive(110000);expected=LOCO_TIMING_ERROR; }
        else imu.roll.value_rad=.35;
        for (int i=0;i<400 && state().state!=STATE_FAULT_HOLD;i++) drive();
        CHECK(state().state==STATE_FAULT_HOLD && state().last_fault.code==expected);
        if (mode!="gap" && mode!="link") CHECK(state().crawl.all_feet_down);
        if (mode=="tilt") {
            RequestContext tipped=request();
            CHECK(locomotion_stop(&tipped).code==LOCO_TROT_TILT);
        }
        imu.roll.value_rad=0;jam=false;drive();
        RequestContext r=request(); CHECK(!locomotion_select_gait(&r,GAIT_CRAWL).accepted);
        CHECK(!locomotion_start(&r).accepted);
        expect_fault=false;
    } else CHECK(false);
    home();
    std::printf("PASS %s, %d checks\n",argv[1],checks);
}
