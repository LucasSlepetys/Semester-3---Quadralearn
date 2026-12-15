/*
 * AI VALIDATION ONLY: run the real normal application against fake pins/UART/ADC.
 * Reuse the PWM edge simulator to catch pending-enable and shutdown regressions.
 * IMU acquisition is stubbed here; its service has its own isolated tests.
 */
#define main previous_output_test_main
#define installed bench_installed
#define output bench_output
#include "ai_servo_output_test.cpp"
#undef output
#undef installed
#undef main

#include "locomotion.h"
#include "locomotion_trial.h"
#include "luna_service.h"
#include "odometry_service.h"
int luna_service_initialize(const LunaSettings *) { return 1; }
void luna_service_update(const ImuSnapshot *,const LocomotionStatus *,uint64_t) {}
#include "request_router.h"
#include "forward_kinematics.h"
#include "internal/standing_posture.h"

static LocomotionConfig test_settings;
static uint64_t imu_stale_stamp;
int imu_initialize(const ImuSettings *,const ImuMountGeometry *) { return 1; }
void imu_update(uint64_t) {}
void imu_get_snapshot(ImuSnapshot *out)
{
    memset(out,0,sizeof(*out));
    out->roll.quality=out->pitch.quality=out->gyro.quality=MEASUREMENT_VALID;
    out->roll.sampled_at_us=out->pitch.sampled_at_us=out->gyro.sampled_at_us=imu_stale_stamp ? imu_stale_stamp : ai_now_us;
    out->yaw=out->roll;
    out->reference_epoch=1;
}

#include "../../src/robot/main.cpp"

static int normal_id=1000;
static uint64_t heartbeat_at;
static LocomotionStatus normal_state(void) { LocomotionStatus s;locomotion_get_status(&s);return s; }
static void enqueue(const char *module,const char *command,const char *params="{}")
{
    char text[512];
    snprintf(text,sizeof(text),"{\"version\":1,\"type\":\"request\",\"id\":%d,\"module\":\"%s\",\"command\":\"%s\",\"params\":%s}\n",normal_id++,module,command,params);
    Serial.input+=text;
}
static void run_robot(uint64_t duration,int heartbeat=1)
{
    uint64_t end=ai_now_us+duration;
    while(ai_now_us<end) {
        if(heartbeat && ai_now_us-heartbeat_at>=250000 && Serial.input.empty()) {
            enqueue("system","heartbeat");heartbeat_at=ai_now_us;
        }
#ifdef AI_TROT_RUNTIME
        // Model the servos following their targets with a 40 ms lag.
        if (ai_now_us % 2000 == 0) {
            ServoOutputReport out=bench_output();
            for (int n=0;n<12;n++) if (out.commanded[n/3][n%3].available) {
                double a=out.commanded[n/3][n%3].servo_angle_deg;
                const ServoJointConfiguration &c=bench_installed.joint[n/3][n%3];
                for (unsigned i=1;i<c.feedback.point_count;i++) {
                    const ServoCalibrationPoint &lo=c.feedback.points[i-1],&hi=c.feedback.points[i];
                    if (a<lo.servo_angle_deg || a>hi.servo_angle_deg) continue;
                    double f=(a-lo.servo_angle_deg)/(hi.servo_angle_deg-lo.servo_angle_deg);
                    double goal=lo.feedback_V+f*(hi.feedback_V-lo.feedback_V)-c.temporary_offsets.feedback_V;
                    voltage[n]+=0.05*(goal-voltage[n]);
                    break;
                }
            }
        }
#endif
        loop();advance(100);
    }
}
static void normal_disable(void)
{
    enqueue("locomotion","disable_pwm");run_robot(100000);
    //An already-transmitting status frame takes about 300 ms at 115200 baud.
    for(int n=0;n<40 && normal_state().state!=STATE_DISABLED;n++) run_robot(10000);
    CHECK(normal_state().state==STATE_DISABLED);
    CHECK(bench_output().progress==OUTPUT_COMPLETED);
    for(int n=0;n<12;n++) CHECK(!attached[n]);
}
int main(void)
{
    configure();Serial.capacity=64;
    locomotion_settings_prepare(&test_settings,&bench_installed);
    setup();run_robot(150000);
    CHECK(writes==0 && rises==0);
    CHECK(normal_state().pwm_state==PWM_DISABLED);
    enqueue("system","heartbeat");run_robot(10000);heartbeat_at=ai_now_us;
    enqueue("locomotion","prepare");run_robot(35000);
    CHECK(normal_state().state==STATE_PREPARING);
    CHECK(bench_output().progress==OUTPUT_COMPLETED);
    for(int n=0;n<12;n++) CHECK(attached[n]);
    //An ADC failure after capture cannot cancel the trajectory or turn PWM off.
    double original_voltage=voltage[1];
#ifndef AI_TROT_RUNTIME
    voltage[1]=NAN;
#endif
    for(int n=0;n<300 && normal_state().state==STATE_PREPARING;n++) run_robot(100000);
    CHECK(normal_state().state==STATE_WAITING_FOR_FLOOR);
#ifndef AI_TROT_RUNTIME
    CHECK(normal_state().problem[LOCO_FEEDBACK_INVALID].active);
#endif
    JointAngles destination;
    CHECK(standing_calculate_targets(&test_settings,&test_settings.initial_posture,&destination).accepted);
    for(int n=0;n<12;n++) {
        CHECK(fabs(bench_output().commanded[n/3][n%3].q_rad-destination.q_rad[n/3][n%3])<1e-10);
        CHECK(attached[n]);
    }
    enqueue("locomotion","confirm_on_floor");run_robot(20000);
    CHECK(normal_state().state==STATE_STANDING && normal_state().ready_for_start);
#ifdef AI_TROT_RUNTIME
    Serial.clock_us=&ai_now_us;
    enqueue("locomotion","select_gait","{\"gait\":\"trot\"}");
    run_robot(400000);
    CHECK(normal_state().gait==GAIT_TROT && !normal_state().start_active);
    enqueue("locomotion","start");run_robot(400000);
    enqueue("locomotion","set_motion","{\"forward_m_s\":0.120,\"yaw_rate_rad_s\":0}");
    unsigned lost=0,good=0;
    for (int i=0;i<320;i++) {
        run_robot(20000);
        OdometrySnapshot o={};
        odometry_service_get_snapshot(&o);
        if (o.status==ODOM_SVC_INSUFFICIENT_STANCE_LEGS) ++lost;
        if (o.status==ODOM_SVC_OK) ++good;
        CHECK(normal_state().start_active && normal_state().state!=STATE_FAULT_HOLD);
    }
    printf("Trot UART / simulated PWM: %u pairs, %u good odometry samples, %u insufficient.\n",
           normal_state().crawl.step_count,good,lost);
    CHECK(normal_state().crawl.step_count>=18 && good>270 && !lost);
    enqueue("locomotion","set_motion","{\"forward_m_s\":0,\"yaw_rate_rad_s\":0}");
    run_robot(900000);
    CHECK(normal_state().start_active && normal_state().crawl.all_feet_down);
    enqueue("locomotion","select_gait","{\"gait\":\"crawl\"}");run_robot(500000);
    CHECK(normal_state().gait==GAIT_TROT);
    enqueue("locomotion","stop");run_robot(7000000);
    CHECK(normal_state().command[CMD_STOP].latest.result==OP_COMPLETED);
    enqueue("locomotion","select_gait","{\"gait\":\"crawl\"}");run_robot(500000);
    CHECK(!normal_state().start_active && normal_state().gait==GAIT_CRAWL);
    CHECK(!clipped);
    normal_disable();
    return 0;
#endif
#ifdef QUADRALEARN_CRAWL_TEST
    //Exercise the exact application hook at real UART throughput with fake PWM.
    Serial.clock_us=&ai_now_us;
    char run_params[160];snprintf(run_params,sizeof(run_params),
        "{\"cycles\":1,\"duration_s\":0,\"forward_m_s\":%.9f,\"yaw_rate_rad_s\":0}",test_settings.crawl.default_forward_m_s);
    enqueue("crawl_test","run",run_params);run_robot(500000);
    CHECK(normal_state().start_active);
    for(int n=0;n<600 && normal_state().state!=STATE_STANDING;n++) {
        run_robot(100000);
        CHECK(normal_state().state!=STATE_FAULT_HOLD && normal_state().state!=STATE_FAULT_STOPPING);
    }
    CHECK(normal_state().command[CMD_STOP].latest.result==OP_NONE);
    CHECK(normal_state().crawl.cycle_count==1 && normal_state().crawl.step_count==4);
    CHECK(normal_state().crawl.all_feet_down && normal_state().start_active);
    CHECK(normal_state().requested_motion.forward_m_s==0);
    run_robot(5000000);
    CHECK(normal_state().state==STATE_STANDING && normal_state().crawl.step_count==4);
    CHECK(normal_state().command[CMD_STOP].latest.result==OP_NONE);
    enqueue("locomotion","stop");run_robot(500000);
    for(int n=0;n<600 && normal_state().command[CMD_STOP].latest.result!=OP_COMPLETED;n++) {
        run_robot(100000);
        CHECK(normal_state().state!=STATE_FAULT_HOLD && normal_state().state!=STATE_FAULT_STOPPING);
    }
    CHECK(normal_state().command[CMD_STOP].latest.result==OP_COMPLETED);
    CHECK(!normal_state().start_active && normal_state().crawl.step_count==4);
    for(int n=0;n<12;n++) CHECK(attached[n]);
    CHECK(clipped==0);normal_disable();
    printf("Crawl application / UART / simulated PWM: %d checks passed.\n",checks);
    return 0;
#endif
    //Exercise the same production JSON route used by the PC, with failed feedback.
    enqueue("locomotion","set_posture","{\"height_m\":0.1658,\"roll_rad\":0,\"pitch_rad\":0}");
    run_robot(100000);CHECK(normal_state().command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS);
    for(int n=0;n<100 && normal_state().command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS;n++) run_robot(100000);
    CHECK(normal_state().command[CMD_SET_POSTURE].latest.result==OP_COMPLETED);
    CHECK(normal_state().planned_posture.height_m==0.1658);
    PostureCommand goal={0.1658,0,0};
    CHECK(standing_calculate_targets(&test_settings,&goal,&destination).accepted);
    for(int n=0;n<12;n++) CHECK(fabs(bench_output().commanded[n/3][n%3].q_rad-destination.q_rad[n/3][n%3])<1e-10);
    //Grounded link loss holds, reconnect alone holds, a fresh request resumes.
    enqueue("locomotion","set_posture","{\"height_m\":0.1608,\"roll_rad\":0.06,\"pitch_rad\":0}");
    run_robot(100000);run_robot(1700000,0);
    CHECK(normal_state().state==STATE_FAULT_HOLD && normal_state().floor_confirmed);
    CHECK(normal_state().last_fault.code==LOCO_CONTROL_LINK_LOST);
    int grounded_writes=writes;
    enqueue("system","heartbeat");run_robot(100000);
    CHECK(writes==grounded_writes && normal_state().state==STATE_FAULT_HOLD);
    enqueue("locomotion","set_posture","{\"height_m\":0.1608,\"roll_rad\":0,\"pitch_rad\":0}");
    run_robot(100000);
    CHECK(normal_state().state==STATE_STANDING && normal_state().command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS);
    for(int n=0;n<100 && normal_state().command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS;n++) run_robot(100000);
    CHECK(normal_state().command[CMD_SET_POSTURE].latest.result==OP_COMPLETED);
    for(int n=0;n<12;n++) CHECK(attached[n]);
    //Stale IMU on the actual app path must hold MCPWM, not detach it.
    imu_stale_stamp=ai_now_us-test_settings.attitude.max_imu_age_us;
    run_robot(30000);
    CHECK(normal_state().state==STATE_FAULT_HOLD && normal_state().last_fault.code==LOCO_IMU_STALE);
    int stale_writes=writes;
    imu_stale_stamp=0;run_robot(200000);
    CHECK(writes==stale_writes && normal_state().state==STATE_FAULT_HOLD);
    for(int n=0;n<12;n++) CHECK(attached[n]);
    enqueue("locomotion","set_posture","{\"height_m\":0.1608,\"roll_rad\":0,\"pitch_rad\":0}");
    run_robot(100000);CHECK(normal_state().state==STATE_STANDING);
    //115200-baud backpressure: telemetry cannot block acquisition or trigger heartbeat loss.
    Serial.clock_us=&ai_now_us;
    run_robot(5000000);
    CHECK(normal_state().state==STATE_STANDING && normal_state().attitude.active);
    ControlLinkSnapshot health;request_router_get_link_snapshot(&health);CHECK(health.healthy);
#ifdef QUADRALEARN_SUPPORT_STEP
    enqueue("support_step","run","{\"leg\":\"FR\",\"mode\":\"small_step\"}");
    run_robot(30000);
    SupportTrialStatus trial_state;
    locomotion_trial_get_status(&trial_state);
    for(int n=0;n<10 && !trial_state.busy;n++) { run_robot(100000);locomotion_trial_get_status(&trial_state); }
    if(!trial_state.busy) printf("Trial admission state=%d code=%d wire tail=%s\n",normal_state().state,trial_state.last_result.code,
        Serial.bench_output.substr(Serial.bench_output.size()>2000 ? Serial.bench_output.size()-2000 : 0).c_str());
    CHECK(trial_state.busy);
    for(int n=0;n<200 && trial_state.phase!=SUPPORT_RAISED_HOLD;n++) {
        run_robot(100000);locomotion_trial_get_status(&trial_state);
    }
    CHECK(trial_state.phase==SUPPORT_RAISED_HOLD);
    CHECK(normal_state().attitude.active && normal_state().planned_posture.height_m==.1608);
    //Link loss with a foot up never detaches PWM or resumes on a heartbeat.
    run_robot(1700000,0);locomotion_trial_get_status(&trial_state);
    CHECK(trial_state.paused && normal_state().state==STATE_FAULT_HOLD);
    int held_writes=writes;run_robot(250000);CHECK(writes==held_writes);
    for(int n=0;n<12;n++) CHECK(attached[n]);
    enqueue("support_step","recover_land");run_robot(30000);
    locomotion_trial_get_status(&trial_state);
    for(int n=0;n<200 && trial_state.busy;n++) {
        run_robot(100000);locomotion_trial_get_status(&trial_state);
    }
    CHECK(trial_state.result==OP_COMPLETED && trial_state.all_feet_down);
    CHECK(normal_state().attitude.active && normal_state().state==STATE_STANDING);
    request_router_get_link_snapshot(&health);CHECK(health.healthy);
#endif
    Serial.clock_us=NULL;Serial.queued=0;run_robot(100000);
    normal_disable();CHECK(clipped==0);
    voltage[1]=original_voltage;run_robot(120000);
    //Placement is still recorded if the link was already lost while waiting for the floor.
    enqueue("locomotion","prepare");run_robot(100000);
    for(int n=0;n<300 && normal_state().state==STATE_PREPARING;n++) run_robot(100000);
    CHECK(normal_state().state==STATE_WAITING_FOR_FLOOR);
    run_robot(1700000,0);
    CHECK(normal_state().state==STATE_WAITING_FOR_FLOOR);
    enqueue("locomotion","confirm_on_floor");run_robot(20000,0);
    CHECK(normal_state().floor_confirmed && normal_state().state==STATE_FAULT_HOLD);
    CHECK(normal_state().last_fault.code==LOCO_CONTROL_LINK_LOST);
    enqueue("system","heartbeat");run_robot(100000);
    CHECK(normal_state().state==STATE_FAULT_HOLD);
    normal_disable();
    //A stalled application must cancel a LOW pending enable before servicing it.
    enqueue("locomotion","prepare");run_robot(3000);
    CHECK(bench_output().progress==OUTPUT_IN_PROGRESS);
    int old_rises=rises;advance(101000);loop();
    CHECK(normal_state().state==STATE_FAULT_HOLD);
    CHECK(normal_state().last_fault.code==LOCO_TIMING_ERROR);
    run_robot(100000);CHECK(rises==old_rises);
    for(int n=0;n<12;n++) CHECK(bench_output().channel[n/3][n%3]==CHANNEL_DISABLED);
    normal_disable();
    //Loss after outputs enabled holds pulses, with no automatic resume.
    enqueue("locomotion","prepare");run_robot(100000);
    CHECK(normal_state().state==STATE_PREPARING);
    run_robot(1700000,0);
    CHECK(normal_state().state==STATE_FAULT_HOLD);
    CHECK(normal_state().last_fault.code==LOCO_CONTROL_LINK_LOST);
    int old_writes=writes;run_robot(200000,0);CHECK(writes==old_writes);
    for(int n=0;n<12;n++) CHECK(attached[n]);
    enqueue("system","heartbeat");run_robot(100000);
    CHECK(normal_state().state==STATE_FAULT_HOLD && writes==old_writes);
    normal_disable();
    //A real output-service hardware failure is returned through the normal app.
    enqueue("locomotion","prepare");run_robot(35000);fail_write=0;run_robot(100000);
    CHECK(normal_state().state==STATE_FAULT_HOLD);
    CHECK(normal_state().last_fault.code==LOCO_OUTPUT_ERROR);
    normal_disable();CHECK(clipped==0);
    printf("Normal application + simulated PWM: %d checks passed; no physical robot.\n",checks);
    return 0;
}
