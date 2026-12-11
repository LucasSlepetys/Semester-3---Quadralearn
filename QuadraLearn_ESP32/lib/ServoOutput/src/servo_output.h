/**
 * @file servo_output.h
 * @brief Instructions and reports exchanged with the servo-output service.
 * That service will convert mathematical angles to calibrated pulses and manage PWM.
 * It shares calibration/mapping data with Feedback; it does not own walking rules.
 * The caller owns trajectories. This service owns conversion and signal state.
 * Diagram: tab 16; tab 02 D05/D08; tab 06 O01-O06.
 */
#ifndef QUADRALEARN_SERVO_OUTPUT_H
#define QUADRALEARN_SERVO_OUTPUT_H

#include "robot_types.h"
#include "servo_configuration.h"

/** @brief Requested output action. Only hold/target actions use the angle array. */
typedef enum {
    OUTPUT_NO_CHANGE,    /**< Preserve existing outputs; this does not disable PWM. */
    OUTPUT_ENABLE_HOLD,  /**< Enable holding at the captured starting angles. */
    OUTPUT_SET_TARGETS,  /**< Apply new approved mathematical angle targets. */
    OUTPUT_DISABLE_PWM   /**< Progress the explicit controlled signal shutdown. */
} OutputAction;

/**
 * @brief One instruction produced by locomotion and passed to ServoOutput.
 * The application passes the instruction on; it does not calculate new targets.
 * instruction_seq associates a requested action with its later output report.
 * Diagram: O01-O02; application handoff A05-A06.
 */
typedef struct {
    uint32_t instruction_seq; /**< Identity of the instruction being reported. */
    OutputAction action;     /**< Preserve, hold, set targets or disable. */
    JointAngles targets;     /**< Mathematical radians; used only for hold/set targets. */
    int selected[LEG_COUNT][JOINT_COUNT]; /**< 1 for each target to apply; others stay unchanged. */
} ServoOutputInstruction;

/** @brief Output-service progress, not measured joint motion. */
typedef enum {
    OUTPUT_IDLE,        /**< No action is being progressed. */
    OUTPUT_IN_PROGRESS, /**< The output action has not finished. */
    OUTPUT_COMPLETED,   /**< The output action was applied. */
    OUTPUT_FAILED,      /**< The action could not be completed. */
    OUTPUT_CANCELLED    /**< Pending enable abandoned while signals were still LOW. */
} OutputProgress;

/** @brief Reported PWM signal state of one joint channel. */
typedef enum {
    CHANNEL_UNKNOWN,  /**< Not yet confirmed; do not treat as disabled. */
    CHANNEL_DISABLED, /**< PWM signal generation is disabled. */
    CHANNEL_ENABLED   /**< PWM signal generation is enabled. */
} PwmChannelState;

/** @brief Output-layer issue for one joint; locomotion decides the overall response. */
typedef enum {
    OUTPUT_ISSUE_NONE,        /**< No output issue reported for this channel. */
    OUTPUT_ISSUE_CALIBRATION, /**< Calibration/mapping prevented output conversion. */
    OUTPUT_ISSUE_PWM          /**< The PWM service reported an output failure. */
} OutputIssue;

/** Admission failure leaves the previously accepted instruction untouched. */
typedef enum {
    OUTPUT_OK, OUTPUT_NOT_READY, OUTPUT_BUSY, OUTPUT_BAD_REQUEST,
    OUTPUT_NOT_DISABLED, OUTPUT_NOT_ENABLED, OUTPUT_BAD_CONFIGURATION,
    OUTPUT_OUTSIDE_LIMITS, OUTPUT_OUTSIDE_TABLE, OUTPUT_HARDWARE_ERROR
} ServoOutputCode;

typedef struct {
    ServoOutputCode code;
    int leg, joint; /**< -1 when the result does not name one joint. */
    double requested_q_rad, min_q_rad, max_q_rad; /**< Bounds for a rejected target. */
} ServoOutputResult;

typedef struct {
    int available; /**< Last successfully submitted pulse, not a physical measurement. */
    double q_rad, servo_angle_deg;
    unsigned int pulse_us;
} ServoAppliedTarget;

/**
 * @brief Output acknowledgement and all twelve channel states/issues.
 * Match instruction_seq with the pending action before declaring completion.
 * Shutdown needs all channels confirmed disabled; unknown/failed is not success.
 * Applied PWM does not prove a joint reached its target. Disabled PWM does not
 * establish that servo electrical power was removed. Diagram: O03-O06.
 */
typedef struct {
    uint32_t instruction_seq; /**< Instruction to which progress refers. */
    OutputProgress progress; /**< Progress of the output action. */
    PwmChannelState channel[LEG_COUNT][JOINT_COUNT]; /**< Confirmed per-channel state. */
    OutputIssue issue[LEG_COUNT][JOINT_COUNT];       /**< Per-channel output issue. */
    ServoAppliedTarget commanded[LEG_COUNT][JOINT_COUNT];
    ServoOutputResult result; /**< Outcome of the accepted operation, including hardware errors. */
} ServoOutputReport;

#ifdef __cplusplus
extern "C" {
#endif
/** Call once at startup. Keep configuration and pin array alive and unchanged.
 * Establishes LOW outputs; never enables a servo. Calls are serialized in the app loop. */
ServoOutputResult servo_output_initialize(const ServoConfiguration *configuration,
                                          const int gpio[LEG_COUNT][JOINT_COUNT]);

/** Check all selected targets/state without changing PWM or the saved instruction.
 * Useful for checking a ramp's destination before accepting the movement. */
ServoOutputResult servo_output_check(const ServoOutputInstruction *instruction);

/** Check the entire selected batch, then apply/prepare it. Never clamps q.
 * now_us is the current ESP32 clock, not dt. Disable always addresses all channels.
 * A hardware failure may partially apply a batch; inspect the per-channel report. */
ServoOutputResult servo_output_submit(const ServoOutputInstruction *instruction, uint64_t now_us);

/** Progress enable/shutdown deadlines without delay(). No trajectory generation. */
void servo_output_update(uint64_t now_us);

/** Cancel a still-pending enable, before any channel has been activated.
 * Used for Hold/PC loss while preparing. Does not disable an enabled channel. */
void servo_output_cancel_pending_enable(void);

/** Copy cached state. Applied output does not establish physical arrival. */
void servo_output_get_report(ServoOutputReport *out);
#ifdef __cplusplus
}
#endif

#endif
