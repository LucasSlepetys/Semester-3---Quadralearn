/**
 * @file locomotion_types.h
 * @brief Public commands, replies and status for the locomotion library.
 * These records describe the agreed interface, not the controller's private state.
 * Other modules receive copies; changing a copy does not command the robot.
 * No behaviour is implemented by these definitions.
 * Diagram: tabs 05, 07 and 08.
 */
#ifndef QUADRALEARN_LOCOMOTION_TYPES_H
#define QUADRALEARN_LOCOMOTION_TYPES_H

#include <stdbool.h>
#include <stdint.h>
#include "robot_types.h"

/** @brief Gait selection. Selection is locked from Start through completion of Stop. R03. */
typedef enum {
    GAIT_CRAWL, /**< Initial supported gait. */
    GAIT_TROT   /**< Alternating diagonal pairs with four-foot overlap. */
} Gait;

/**
 * @brief Requested base body posture, supplied as one complete record.
 * Height is the body-origin height above the assumed ground, not servo/hip clearance.
 * Roll/pitch use the agreed robot-axis, gravity-referenced convention.
 * This is a target, not a measurement; balance planning may add intentional shifts.
 * Diagram: R04, S05.
 */
typedef struct {
    double height_m;  /**< Requested body-origin height [m]. */
    double roll_rad;  /**< Requested base body roll [rad]. */
    double pitch_rad; /**< Requested base body pitch [rad]. */
} PostureCommand;

/**
 * @brief Persistent forward/backward velocity and yaw-rate request.
 * Speed is along the robot's horizontal heading; there is no sideways command.
 * Both zero requests landing/hold while retaining Start permission.
 * Diagram: R05, R09.
 */
typedef struct {
    double forward_m_s;    /**< Signed forward velocity [m/s]; negative is backward. */
    double yaw_rate_rad_s; /**< Signed yaw rate [rad/s]; turning in place is allowed. */
} MotionCommand;

/**
 * @brief Caller identity and ESP32 handling time for one request.
 * The caller supplies request_id for correlation, not automatic deduplication.
 * now_us is added locally from the ESP32 clock; it is not a JSON input parameter.
 * Diagram: R06, R08.
 */
typedef struct {
    uint32_t request_id; /**< Echoed in the reply and relevant operation record. */
    uint64_t now_us;     /**< ESP32 time at request handling [us]. */
} RequestContext;

/**
 * @brief Fixed result/reason codes used in replies, readiness and problem reports.
 * Read the field's context: an unmet readiness condition is not automatically a fault.
 * Success/repeat codes are never active problems. LOCO_CODE_COUNT is an array size.
 * JSON names will be encoded by Communication; these are not raw wire values.
 * Diagram: P05-P07.
 */
typedef enum {
    LOCO_OK,                    /**< Request/operation accepted or completed normally. */
    LOCO_ALREADY_ACTIVE,        /**< Start permission is already active. */
    LOCO_ALREADY_STOPPING,      /**< The existing stop sequence continues. */
    LOCO_ALREADY_STOPPED,       /**< Already stopped at the chosen standing footprint. */
    LOCO_ALREADY_DISABLED,      /**< Output already confirmed disabled. */
    LOCO_INVALID_ARGUMENT,      /**< The supplied arguments are invalid. */
    LOCO_NOT_INITIALIZED,       /**< Locomotion has not been initialized. */
    LOCO_INVALID_CONFIGURATION, /**< Required configuration is missing/invalid. */
    LOCO_NOT_ALLOWED,           /**< Request not allowed in the current state. */
    LOCO_UNSUPPORTED_GAIT,      /**< The requested gait is not implemented. */
    LOCO_NOT_READY,             /**< Start conditions are not all satisfied. */
    LOCO_NOT_PREPARED,          /**< Supported preparation is incomplete/invalidated. */
    LOCO_NOT_ON_FLOOR,          /**< Operator floor confirmation has not been recorded. */
    LOCO_POSTURE_BUSY,          /**< Planned posture adjustment is still in progress. */
    LOCO_STOPPING,              /**< Stopping must finish before the request can proceed. */
    LOCO_PWM_NOT_READY,         /**< Required output state is not confirmed. */
    LOCO_BLOCKING_FAULT,        /**< An active fault prevents the requested operation. */
    LOCO_FEEDBACK_INVALID,      /**< Joint feedback quality is unsuitable. */
    LOCO_FEEDBACK_STALE,        /**< Joint feedback is too old for its required use. */
    LOCO_IMU_INVALID,           /**< Required IMU data is invalid/unavailable. */
    LOCO_IMU_STALE,             /**< Required IMU data is too old. */
    LOCO_UNREACHABLE_TARGET,    /**< A requested mathematical target cannot be reached. */
    LOCO_JOINT_LIMIT,           /**< A target exceeds a usable installed joint limit. */
    LOCO_RATE_LIMIT,            /**< A requested movement exceeds an allowed rate. */
    LOCO_OUTPUT_ERROR,          /**< The output service reported a failure. */
    LOCO_TIMING_ERROR,          /**< Movement timing cannot be progressed as required. */
    LOCO_CONTROL_LINK_LOST,     /**< Remote movement interrupted; explicit recovery required. */
    LOCO_STAGE_UNAVAILABLE,     /**< Requested optional stage is unavailable. */
    LOCO_SUPPORT_GEOMETRY,      /**< Planned contacts cannot form a flat support polygon. */
    LOCO_SUPPORT_MARGIN,        /**< Estimated CoM is outside the required inset support. */
    LOCO_SHIFT_LIMIT,           /**< Horizontal shift exceeds its configured bound. */
    LOCO_TRIAL_BUSY,            /**< Finish or recover the single-leg trial first. */
    LOCO_TROT_TILT, LOCO_TROT_TRACKING, LOCO_TROT_DURATION,
    LOCO_CODE_COUNT            /**< Number of code slots; not a reported result. */
} LocoCode;

/**
 * @brief Immediate admission result; acceptance is not physical motion completion.
 * Rejection preserves accepted settings and existing valid work.
 * Use LEG_NONE/JOINT_NONE when no location applies. Read bounds only when
 * has_angle_details is true; these are mathematical radians. Diagram: R07.
 */
typedef struct {
    uint32_t request_id;    /**< Echo of RequestContext.request_id. */
    bool accepted;         /**< Whether this request was accepted. */
    LocoCode code;          /**< Fixed acceptance/rejection reason. */
    LegId leg;             /**< Affected leg, or LEG_NONE. */
    JointId joint;         /**< Affected joint, or JOINT_NONE. */
    bool has_angle_details; /**< Whether the following three fields apply. */
    double angle_rad;      /**< Reported offending mathematical angle [rad]. */
    double minimum_rad;    /**< Applicable lower mathematical bound [rad]. */
    double maximum_rad;    /**< Applicable upper mathematical bound [rad]. */
} RequestResult;

/**
 * @brief Command slots in status. get_status creates no operation record.
 * Motion storage has its own slot; it never replaces prepare/stop progress.
 * Diagram: P01.
 */
typedef enum {
    CMD_SET_POSTURE,
    CMD_SELECT_GAIT,
    CMD_SET_MOTION,
    CMD_PREPARE,
    CMD_CONFIRM_ON_FLOOR,
    CMD_START,
    CMD_STOP,
    CMD_DISABLE_PWM,
    CMD_COUNT /**< Number of command slots; not a command. */
} LocoCommand;

/** @brief Outcome of the relevant accepted operation, separate from admission. P01. */
typedef enum {
    OP_NONE,        /**< No operation recorded in this slot. */
    OP_IN_PROGRESS, /**< Planned work is unfinished. */
    OP_COMPLETED,   /**< Planned work or command storage has finished. */
    OP_FAILED,      /**< The accepted work could not finish. */
    OP_INTERRUPTED, /**< Another action interrupted the work. */
    OP_SUPERSEDED   /**< A newer accepted target replaced this work. */
} OperationResult;

/** @brief Current/recent planned step of an operation. P01. */
typedef enum {
    STAGE_NONE,
    STAGE_STORED,
    STAGE_INITIAL_HOLD,
    STAGE_MOVING_TO_STAND,
    STAGE_ADJUSTING_POSTURE,
    STAGE_LANDING,
    STAGE_RETURNING_FEET,
    STAGE_DISABLING_PWM,
    STAGE_FINISHED
} OperationStage;

/**
 * @brief One operation's identity, progress and result.
 * request_id identifies its original accepted request. Ignore other fields for OP_NONE.
 * The containing command slot identifies which function was requested. Diagram: P02.
 */
typedef struct {
    uint32_t request_id;    /**< Original request, not the latest motion update. */
    OperationResult result; /**< In progress, completed, failed, interrupted or superseded. */
    OperationStage stage;  /**< Planned step currently/recently reached. */
    LocoCode code;          /**< Fixed result/reason associated with the operation. */
} OperationRecord;

/**
 * @brief Bounded progress history for one command category.
 * Keeps a previous terminal result visible while a newer operation is active.
 * Rejected requests do not replace these records. This is not a complete event log.
 * Diagram: P02, P07.
 */
typedef struct {
    OperationRecord latest;        /**< Latest accepted operation in this category. */
    OperationRecord last_finished; /**< Latest terminal result, including failure/replacement. */
} CommandProgress;

/** @brief Whether an active problem is a warning or a fault. P03. */
typedef enum {
    SEVERITY_WARNING,
    SEVERITY_FAULT
} ProblemSeverity;

/** @brief Actual response to a problem; never an automatic PWM-disable instruction. P03. */
typedef enum {
    RESPONSE_NONE,            /**< No movement response is being reported. */
    RESPONSE_CONTINUING,      /**< Continue the current valid operation. */
    RESPONSE_LANDING_TO_HOLD, /**< Progress a feasible landing, then hold. */
    RESPONSE_HOLDING_TARGETS  /**< Hold the last valid targets. */
} ProblemResponse;

/** Required IMU stream and precise failure; no automatic PWM shutdown. */
typedef enum { IMU_STREAM_NONE, IMU_STREAM_ROLL, IMU_STREAM_PITCH,
               IMU_STREAM_GYRO, IMU_STREAM_REFERENCE } ImuProblemStream;
typedef enum { IMU_CAUSE_NONE, IMU_CAUSE_UNAVAILABLE, IMU_CAUSE_INVALID,
    IMU_CAUSE_NONFINITE, IMU_CAUSE_FUTURE_TIME, IMU_CAUSE_STALE,
    IMU_CAUSE_REFERENCE_CHANGED, IMU_CAUSE_EULER_SINGULARITY } ImuProblemCause;
typedef struct {
    ImuProblemStream stream;
    ImuProblemCause cause; /**< NONE means the other fields do not apply. */
    MeasurementQuality quality;
    uint64_t sampled_at_us, maximum_age_us;
    uint32_t reference_epoch, expected_epoch;
} ImuProblemDetails;

/**
 * @brief One problem entry; its array index supplies the LocoCode.
 * Multiple legs/joints can be identified. No location flags means a whole-system
 * or unlocated issue. In the active-problem array, other fields matter only if active.
 * Diagram: P04-P05.
 */
typedef struct {
    bool active;             /**< This problem is currently present. */
    ProblemSeverity severity; /**< Warning or fault. */
    ProblemResponse response; /**< Response actually being performed. */
    bool operator_required;  /**< Operator intervention is required. */
    ImuProblemDetails imu; /**< Details at detection; fresh data does not clear a fault. */
    bool affected_leg[LEG_COUNT];                 /**< Affected leg flags. */
    bool affected_joint[LEG_COUNT][JOINT_COUNT];   /**< Affected joint flags. */
} ProblemStatus;

/**
 * @brief Retained latest fault for diagnosis; its presence alone is not a blocker.
 * details is the recorded fault information, not a fresh active-problem query.
 * Use status.problem to determine what is active now. Diagram: P04-P05.
 */
typedef struct {
    bool valid;             /**< A fault has been recorded; otherwise ignore the remaining fields. */
    LocoCode code;          /**< Recorded fault code. */
    uint64_t occurred_at_us; /**< ESP32 occurrence time [us]. */
    ProblemStatus details; /**< Recorded severity, response and affected locations. */
} LastFault;

/** @brief Overall locomotion activity; inspect start_active separately. S01, S06. */
typedef enum {
    STATE_DISABLED,
    STATE_PREPARING,
    STATE_WAITING_FOR_FLOOR,
    STATE_STANDING,
    STATE_WALKING,
    STATE_PAUSING,        /**< Zero-motion landing; Start permission remains active. */
    STATE_STOPPING,       /**< Explicit stop and nominal-footprint return; Start is off. */
    STATE_FAULT_STOPPING,
    STATE_FAULT_HOLD,
    STATE_DISABLING_PWM,
    STATE_SUPPORT_TEST  /**< A finite trial; continuous walking permission remains off. */
} LocoState;

/** @brief Aggregate output state derived from the output service, not servo power. S02. */
typedef enum {
    PWM_UNKNOWN,
    PWM_DISABLED,
    PWM_ENABLING,
    PWM_ENABLED,
    PWM_DISABLING,
    PWM_PARTIAL /**< Mixed/incomplete channel state; not all channels confirmed in the requested state. */
} PwmState;

/** @brief Planned foot phase; not a foot-contact or load measurement. S03. */
typedef enum {
    PHASE_STANCE,
    PHASE_SWING
} LegPhase;

/**
 * @brief One leg's planned phase and transitions in the published control update.
 * valid is false before floor confirmation and after disable. Reads never clear flags.
 * Compare boot_id and update_seq before counting a flag again; counters reveal missed
 * transitions within a boot, not their exact times. Diagram: S03, S07-S08.
 */
typedef struct {
    bool valid;                /**< Whether the planned phase may be interpreted. */
    LegPhase phase;            /**< Current planned stance/swing when valid. */
    bool lift_off;             /**< Stance-to-swing in this published control update. */
    bool touchdown;            /**< Swing-to-stance in this published control update. */
    uint32_t transition_count; /**< Accumulated planned phase transitions within this boot. */
} LegPhaseStatus;

/** Correction bound bits, per roll/pitch axis; LIMITED is not itself a fault. */
typedef enum { ATTITUDE_ANGLE_LIMIT=1, ATTITUDE_RATE_LIMIT=2,
               ATTITUDE_INTEGRAL_LIMIT=4, ATTITUDE_JOINT_RATE_LIMIT=8 } AttitudeLimit;
/** Grounded controller diagnostics. P/D/I are pre-limit; correction is acknowledged. */
typedef struct {
    bool enabled, active, limited, recovery_required;
    PostureCommand reference_posture; /**< Clean moving reference, before correction. */
    AngleMeasurement measured_roll, measured_pitch; /**< Robot frame, with original metadata. */
    MeasurementQuality gyro_quality;
    uint64_t gyro_sampled_at_us;
    uint32_t reference_epoch;
    double correction_rad[2], p_rad[2], d_rad[2], i_rad[2]; /**< Roll, pitch. */
    unsigned limit_flags[2]; /**< Bitwise AttitudeLimit values. */
} AttitudeCorrectionStatus;

/** Planned crawl phase; CHECKING holds while bounded lookahead runs. */
typedef enum { CRAWL_IDLE, CRAWL_CHECKING, CRAWL_TRANSFER, CRAWL_SHIFT_HOLD,
    CRAWL_LIFT, CRAWL_MOVE, CRAWL_LOWER, CRAWL_BOUNDARY, CRAWL_RETURN_BODY,
    CRAWL_COMPLETE, CRAWL_PAUSED } CrawlPhase;
/** World-frame foot BOTTOMS and body reference; not measured odometry/contact. */
typedef struct {
    bool valid, returning_nominal, all_feet_down;
    CrawlPhase phase;
    LegId swing_leg; /**< NONE outside a planned swing. */
    uint32_t cycle_count, step_count; /**< Walking only; return steps excluded. */
    double reference_xy_W_m[2], body_origin_W_m[3], heading_rad;
    double support_shift_W_m[2], foot_bottom_W_m[LEG_COUNT][3];
    double estimated_com_W_m[3], predicted_margin_m, joint_headroom_rad;
} CrawlStatus;

/**
 * @brief Coherent public snapshot copied by locomotion_get_status.
 * Locomotion publishes this record; callers may read/modify their own copies only.
 * Readiness reasons, active problems and retained history have different meanings.
 * Planned motion/phase/completion do not measure odometry, foot contact or balance.
 * Diagram: S04-S09; nested records on tabs 05 and 08.
 */
typedef struct {
    uint32_t boot_id;          /**< New boot identity invalidates comparisons with old counters/IDs. */
    uint64_t update_seq;       /**< Published control snapshot identity; repeated reads may match. */
    uint64_t timestamp_us;     /**< ESP32 time of this published snapshot [us]. */
    LocoState state;           /**< Overall activity. */
    PwmState pwm_state;        /**< Aggregate confirmed/pending PWM state. */
    bool prepared;            /**< Supported preparation completed and not invalidated. */
    bool floor_confirmed;     /**< Operator confirmed placement; not sensed contact. */
    bool start_active;        /**< Walking permission, separate from current velocity. */
    bool ready_for_start;     /**< Logical conditions for a new Start are satisfied. */
    bool readiness_reason[LOCO_CODE_COUNT]; /**< All unmet Start conditions, indexed by code. */
    PostureCommand requested_posture; /**< Latest accepted base posture, not IMU readings. */
    PostureCommand planned_posture; /**< Geometric posture of the last acknowledged target batch. */
    bool planned_posture_valid; /**< False during preparation, after disable or output failure. */
    AttitudeCorrectionStatus attitude; /**< Correction never changes requested_posture. */
    CrawlStatus crawl; /**< Repeating crawl / return progress; planned values. */
    unsigned trot_slow_frames, trot_wait_frames, trot_peak_loop_us, trot_peak_math_us;
    uint64_t trot_settle_us;
    Gait gait;                /**< Latest accepted gait selection. */
    MotionCommand requested_motion; /**< Latest accepted forward/yaw pair. */
    MotionCommand applied_motion;   /**< Instantaneous travel-reference rate; excludes support sway, not odometry. */
    bool motion_request_valid; /**< Whether motion_request_id identifies an accepted request. */
    uint32_t motion_request_id; /**< Latest accepted motion request; separate from finite actions. */
    CommandProgress command[CMD_COUNT];       /**< Per-command current/recent results. */
    LegPhaseStatus leg[LEG_COUNT];            /**< All four legs, regardless of UI selection. */
    ProblemStatus problem[LOCO_CODE_COUNT];   /**< All active problem slots, indexed by code. */
    LastFault last_fault;     /**< Retained diagnostic history; not an automatic current blocker. */
} LocomotionStatus;

#endif
