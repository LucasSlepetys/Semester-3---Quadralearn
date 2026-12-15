/**
 * @file locomotion.h
 * @brief Public C-style locomotion interface: nine caller operations and application hooks.
 * Preparation, grounded posture, IMU correction and repeating crawl are implemented.
 * Trot is deferred; the application owns the cooperative update loop.
 * The application serializes all calls; this interface does not promise concurrent callers.
 * Input records are consumed/copied during calls. Configuration remains available for runtime.
 * All required pointers are non-null. Angles are radians; time uses the ESP32 clock.
 * Diagram: tab 03 A01/A08 and tab 04 API01-API09.
 */
#ifndef QUADRALEARN_LOCOMOTION_H
#define QUADRALEARN_LOCOMOTION_H

#include "locomotion_types.h"
#include "servo_feedback.h"
#include "imu.h"
#include "servo_output.h"

/**
 * @brief Shared configuration view, defined in Configuration/src/locomotion_settings.h.
 * References authoritative geometry and installed servo configuration.
 * Diagram: D07, F06.
 */
typedef struct LocomotionConfig LocomotionConfig;

/* C linkage also permits callers compiled as C; implementation may remain .cpp. */
#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the private locomotion instance at application startup. A01.
 * @param config Shared settings; keep them alive and unchanged for the runtime.
 * @param boot_id Application-supplied identity for this ESP32 boot.
 * @return LOCO_OK or a configuration/initialization reason.
 * Does not enable PWM or read hardware. Start begins off. The application owns
 * hardware startup and supplies initial snapshots before movement requests (A02).
 * This is not a request for the PC/Pi and is not an in-motion reset operation.
 */
LocoCode locomotion_initialize(
    const LocomotionConfig *config,
    uint32_t boot_id
);

/**
 * @brief Progress locomotion from supplied inputs and publish its latest status. A08.
 * @param now_us Current ESP32 time [us], shared with sensor timestamps.
 * @param feedback Latest joint measurements, already converted to mathematical angles.
 * @param imu Latest robot-axis attitude measurements and quality.
 * @param output_report Latest output-service acknowledgement and channel states.
 * @param out_instruction Caller-owned record receiving the next output instruction.
 * The application calls this once per cooperative pass; movement advances only
 * when due. It does not read ADC/IMU/UART or write PWM registers itself.
 * The application passes the instruction to ServoOutput, then returns its report
 * on a later pass. Command admission uses the previously supplied snapshots (A09).
 * Preparation timing is configured in locomotion_settings.cpp; elapsed time is measured.
 */
void locomotion_update(
    uint64_t now_us,
    const JointFeedbackSnapshot *feedback,
    const ImuSnapshot *imu,
    const ServoOutputReport *output_report,
    ServoOutputInstruction *out_instruction
);

/**
 * @brief Store or smoothly adjust the requested base body posture. API01.
 * @param request Caller ID and ESP32 handling time.
 * @param posture Complete height [m], roll [rad] and pitch [rad] target.
 * @return Immediate acceptance/rejection; rejection preserves the accepted posture.
 * Allowed before prepare, or grounded and explicitly stopped with Start off.
 * Locked during preparation, before floor confirmation, while Start is active
 * and during stopping. A newer valid target supersedes an adjustment smoothly.
 * Completion: command[CMD_SET_POSTURE] reports storage or planned adjustment
 * completion. That completion is not an IMU settling test; correction continues.
 * @note Grounded changes use fixed planned feet plus bounded robot-frame IMU correction.
 * A fresh valid request can recover a grounded link/IMU hold with healthy inputs/outputs.
 * Fresh measurements alone never resume the interrupted adjustment.
 */
RequestResult locomotion_set_posture(
    const RequestContext *request,
    const PostureCommand *posture
);

/**
 * @brief Store the gait to use for the next Start. API02.
 * @param request Caller ID and ESP32 handling time.
 * @param gait GAIT_CRAWL (boot default) or GAIT_TROT.
 * @return Acceptance when stored, or a fixed rejection such as unsupported gait.
 * Allowed before Start or after an explicit Stop finishes. Does not move or
 * enable output. Unsupported selection preserves the previous gait.
 * Completion: command[CMD_SELECT_GAIT] is completed and status.gait is updated.
 * @note A zero motion request retains Start and cannot unlock selection.
 */
RequestResult locomotion_select_gait(
    const RequestContext *request,
    Gait gait
);

/**
 * @brief Store the latest forward/backward speed and yaw-rate pair. API03.
 * @param request Caller ID and ESP32 handling time.
 * @param motion Signed forward velocity [m/s] and yaw rate [rad/s]; no sideways input.
 * @return Admission/storage result, not confirmation of the achieved speed.
 * A valid pair may be stored while disabled, preparing, standing, walking or stopping.
 * With Start active it changes motion smoothly, without resetting phase or contacts.
 * Both zero: finish landing and hold final contacts with Start still active.
 * Nonzero received during that landing waits for landing to finish, then resumes.
 * After explicit Stop it only stores: a fresh Start is needed. Crossing zero while
 * smoothing a reversal is not itself a pause. Read requested/applied_motion in status.
 * @note Upcoming steps use the latest pair; an airborne target stays fixed.
 */
RequestResult locomotion_set_motion(
    const RequestContext *request,
    const MotionCommand *motion
);

/**
 * @brief Capture the supported starting pose, hold it and move smoothly to standing. API04.
 * @param request Caller ID and ESP32 handling time; no external starting-angle input.
 * @return Initial acceptance/rejection, identifying a leg/joint when applicable.
 * Requires PWM off, no active preparation, valid configuration and all 12 supplied
 * feedback samples fresh, valid and within usable installed limits/clearances.
 * The operator supports the body with feet clear. HOME is not a required start pose.
 * Capture angles once, enable measured hold, then move toward the stored standing pose.
 * Completion: command[CMD_PREPARE] completes in STATE_WAITING_FOR_FLOOR; keep holding,
 * Start off. After capture, bad feedback is warning-only. If progress fails, hold
 * the last valid targets and report the problem; do not automatically disable PWM.
 */
RequestResult locomotion_prepare(
    const RequestContext *request
);

/**
 * @brief Record the operator's placement of the prepared robot on a flat floor. API05.
 * @param request Caller ID and ESP32 handling time.
 * @return Acceptance when placement is recorded, or rejection if not allowed.
 * Allowed after preparation while holding in STATE_WAITING_FOR_FLOOR.
 * Unlock posture/gait settings and begin IMU correction when usable; keep Start off.
 * Missing IMU data does not reject placement: hold, report it and keep Start readiness
 * false until usable. Completion is recorded confirmation, not measured foot contact.
 * @note Missing IMU latches a hold; a fresh set_posture explicitly recovers once healthy.
 */
RequestResult locomotion_confirm_on_floor(
    const RequestContext *request
);

/**
 * @brief Grant walking permission with the already accepted settings. API06.
 * @param request Caller ID and ESP32 handling time.
 * @return Acceptance, ALREADY_ACTIVE, or a fixed readiness rejection.
 * Requires preparation/floor confirmation, finished planned posture adjustment,
 * usable required IMU data, ready output and no stopping/blocking fault.
 * Early Start is rejected, not queued. Do not add a new all-feedback startup gate.
 * Zero motion may stay standing with Start active. Repeated Start does not reset
 * phase or ramps. Completion means permission is active, not that walking is finished.
 * Read ready_for_start/readiness_reason before a new Start after explicit/fault stop.
 * @note The gait clock runs in locomotion_update, not in this call.
 */
RequestResult locomotion_start(
    const RequestContext *request
);

/**
 * @brief Clear Start, land and return feet to the chosen standing footprint. API07.
 * @param request Caller ID and ESP32 handling time.
 * @return Acceptance, ALREADY_STOPPING, ALREADY_STOPPED or NOT_ON_FLOOR as applicable.
 * Allowed only after floor confirmation. Keep PWM and posture/IMU correction active.
 * Finish landing, then reposition feet one at a time; skip feet already close enough.
 * During stopping store motion requests, but reject Start/new posture/gait requests.
 * An existing posture adjustment may finish. Repetition does not restart the stop.
 * Completion: command[CMD_STOP] completes after planned landing/repositioning, with
 * Start off. Failure reports the actual fault/hold response, not false completion.
 * @note After a fault, a fresh Stop with healthy IMU/link/output explicitly plans
 * a vertical landing from the held pose, then nominal restoration. It never resumes
 * walking. If that path fails its checks, targets remain held and the fault is reported.
 */
RequestResult locomotion_stop(
    const RequestContext *request
);

/**
 * @brief Request the explicit operator-controlled PWM signal shutdown. API08.
 * @param request Caller ID and ESP32 handling time.
 * @return Immediate acceptance or ALREADY_DISABLED when already confirmed off.
 * Allowed in every operating state. Clear Start, block new targets and interrupt
 * active operations; do not first land or reposition. Fault handling must not call this.
 * Completion: wait for the matching output report and all 12 channels disabled;
 * report STATE_DISABLING_PWM until then and PWM_DISABLED only when confirmed.
 * Invalidate preparation/floor confirmation; sensing and calibration remain available.
 * Report failed channels. This does not claim that servo power has been disconnected.
 */
RequestResult locomotion_disable_pwm(
    const RequestContext *request
);

/**
 * @brief Copy the latest coherent public status without advancing anything. API09.
 * @param out_status Caller-owned storage receiving a LocomotionStatus copy.
 * Available in disabled, active and fault states. No fresh sensor acquisition,
 * gait update, transition-flag clearing or operation record is triggered by a read.
 * Compare boot_id/update_seq before interpreting repeated transition flags.
 * Local callers read this struct; Communication adds the JSON request ID when
 * replying to get_status. Editing the returned copy does not change locomotion.
 */
void locomotion_get_status(
    LocomotionStatus *out_status
);

/** Application hook: interrupt preparation or grounded adjustment on heartbeat loss.
 * Hold valid targets, report the fault and never resume automatically or disable PWM.
 * The application also cancels a still-pending output enable before servicing it.
 * Grounded recovery uses set_posture with all feet down, or Stop to land/return.
 * Preparation still requires Disable/Prepare.
 */
void locomotion_notify_control_loss(uint64_t now_us);

/** Peak elapsed time while trot is armed, measured by the hardware loop. */
void locomotion_record_timing(uint32_t loop_us, uint32_t math_us);

#ifdef __cplusplus
}
#endif

#endif
