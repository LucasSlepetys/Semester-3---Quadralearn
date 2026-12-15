/*
 * Normal robot application: services, preparation and grounded posture requests.
 * One loop owns calls and time; Communication never advances the movement itself.
 * Only Locomotion instructions reach ServoOutput. Existing bench builds stay separate.
 * Grounded PID and repeating crawl use the same services; tests only add a limiter.
 */
#include <Arduino.h>
#include "robot_runtime.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "hardware_settings.h"
#include "locomotion_settings.h"
#include "locomotion.h"
#include "communication.h"
#include "request_router.h"
#ifdef QUADRALEARN_SUPPORT_STEP
#include "../bench/support_step/support_step_app.h"
#endif

#ifdef QUADRALEARN_CRAWL_TEST
#include "../bench/crawl_test/crawl_test_app.h"
#endif

static ServoConfiguration installed;
static LocomotionConfig settings;
static uint32_t observed_link_losses;
static int failed_submission;
static ServoOutputReport submission_failure;
static JointFeedbackSnapshot feedback;
static ImuSnapshot imu;
static ServoOutputReport output;
static LocomotionStatus state;

//Initialize shared services once; Start is off and PWM remains disabled.
void robot_runtime_initialize(void)
{   
    //! Prepare shared modules and settings:
    servo_configuration_prepare(&installed);
    locomotion_settings_prepare(&settings,&installed);

    //! Prepares servo output service with PWM initially disabled
    servo_output_initialize(&installed,ROBOT_SERVO_PWM_GPIO);

    //! Configures feedback acquisition and its angle conversion
    servo_feedback_initialize(&ROBOT_FEEDBACK_SETTINGS,&installed);

    //! Begins IMU startup using its connection settings and robot mounting orientation
    imu_initialize(&ROBOT_IMU_SETTINGS,&ROBOT_GEOMETRY.imu_mount);

    //! Opens the PC/Rasberry Pi UART connection
    communication_initialize(ROBOT_COMMUNICATION_SETTINGS.baud_rate);

    //! Initializes the locomotion with START off
    locomotion_initialize(&settings,esp_random());

    //! Prepares JSON requests handling, replies, status messages and heartbeat monitoring
    request_router_initialize(&ROBOT_COMMUNICATION_SETTINGS,&settings);

    //! 
    servo_feedback_get_snapshot(&feedback);
    imu_get_snapshot(&imu);
    servo_output_get_report(&output);
    ServoOutputInstruction instruction;
    locomotion_update((uint64_t)esp_timer_get_time(),&feedback,&imu,&output,&instruction);

    
#ifdef QUADRALEARN_SUPPORT_STEP
    support_step_app_initialize(&settings);
#endif
#ifdef QUADRALEARN_CRAWL_TEST
    crawl_test_app_initialize();
#endif
}

//Run one cooperative pass through sensing, requests, locomotion and output.
void robot_runtime_update(void)
{
    servo_feedback_update((uint64_t)esp_timer_get_time());
    imu_update((uint64_t)esp_timer_get_time());
    communication_update();
    uint64_t now_us = (uint64_t)esp_timer_get_time();
    request_router_update(now_us);
    ControlLinkSnapshot link;
    request_router_get_link_snapshot(&link);
    if (link.loss_count!=observed_link_losses) {
        observed_link_losses = link.loss_count;
        servo_output_cancel_pending_enable();
        locomotion_notify_control_loss(now_us);
    }
    //Floor confirmation cannot start correction on an already-lost remote link.
    if (!link.healthy) locomotion_notify_control_loss(now_us);
    servo_feedback_get_snapshot(&feedback);
    imu_get_snapshot(&imu);
    servo_output_get_report(&output);
    if (failed_submission) { output = submission_failure; failed_submission = 0; }
    ServoOutputInstruction instruction;
    static uint64_t previous_pass;
    uint64_t math_start=(uint64_t)esp_timer_get_time();
    locomotion_update(now_us,&feedback,&imu,&output,&instruction);
    locomotion_record_timing(previous_pass ? (uint32_t)(now_us-previous_pass) : 0,
        (uint32_t)((uint64_t)esp_timer_get_time()-math_start));
    previous_pass=now_us;
#ifdef QUADRALEARN_CRAWL_TEST
    crawl_test_app_update(now_us,link.healthy);
#endif
    locomotion_get_status(&state);
    //Cancel a LOW pending enable before servicing its deadline after any interruption.
    if (state.state!=STATE_PREPARING) servo_output_cancel_pending_enable();
    if (instruction.action!=OUTPUT_NO_CHANGE) {
        ServoOutputResult r = servo_output_submit(&instruction,now_us);
        if (r.code!=OUTPUT_OK) {
            servo_output_get_report(&submission_failure);
            submission_failure.instruction_seq = instruction.instruction_seq;
            submission_failure.progress = OUTPUT_FAILED; submission_failure.result = r;
            failed_submission = 1;
        }
    }
    servo_output_update(now_us);
    communication_update();
}
