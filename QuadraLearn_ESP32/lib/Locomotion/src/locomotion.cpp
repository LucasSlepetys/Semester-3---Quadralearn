/*
 * Normal posture coordinator: prepare, confirm floor and adjust planted-foot posture.
 * Receives sensor/output snapshots; publishes instructions, never writes hardware.
 * Feedback after capture warns only. Faults hold; only explicit Disable turns PWM off.
 * Repeating crawl and nominal return share the grounded correction/IK pipeline.
 */
#include "locomotion.h"
#include "locomotion_settings.h"
#include "internal/standing_posture.h"
#include "internal/posture_controller.h"
#include "internal/attitude_correction.h"
#include "internal/support_step.h"
#include "internal/crawl_controller.h"
#include "internal/trot_controller.h"
#include "coordinate_transform.h"
#include <math.h>
#include <string.h>

enum PrepareStep { PREP_IDLE, PREP_ENABLE, PREP_WAIT_ENABLE, PREP_RAMP, PREP_WAIT_FINAL };
static const LocomotionConfig *config;
static LocomotionStatus status;
static JointFeedbackSnapshot feedback_cache;
static ServoOutputReport output_cache;
static ImuSnapshot imu_cache;
static AttitudeCorrection attitude, attitude_candidate;
static PostureCommand corrected_candidate;
static JointAngles captured, destination;
static StandingTransition transition;
static PostureController posture, posture_candidate;
static int posture_goal_pending, posture_output_pending, control_loss_pending;
static PrepareStep step;
static int initialized, configured, primed, captured_valid, waiting_output, disable_requested;
static uint32_t sequence, awaited_sequence;
static uint64_t last_update_us, last_target_us, sent_at_us;
static SupportTrialStatus trial;
static SupportStepTiming trial_timing;
static LocomotionConfig *trial_config; //Same settings owner; only the trial adapter can edit RAM tuning.
static SupportStepMotion trial_motion, trial_checked, trial_candidate;
static SupportStepPreview trial_preview;
static SupportStepPose trial_pose, trial_pose_candidate;
static RequestContext trial_request;
enum TrialAction { TRIAL_NONE, TRIAL_PREVIEW, TRIAL_RUN, TRIAL_STOP, TRIAL_RECOVER };
static TrialAction trial_action, trial_check_action;
static int trial_checking, trial_output_pending, trial_has_pose;

static CrawlController crawl, crawl_candidate;
static int crawl_output_pending, crawl_request_pending, crawl_fault_stop;

static TrotController trot;
static bool trot_output_pending, gait_locked;
static uint64_t trot_since_us, tracking_bad_since[LEG_COUNT][JOINT_COUNT];
static LocoCode trot_guard;

static void reset_trot(void)
{
    trot_reset(&trot);
    trot_output_pending=false; trot_since_us=0; trot_guard=LOCO_OK;
    memset(tracking_bad_since,0,sizeof(tracking_bad_since));
}
static int crawl_state(void)
{
    return status.state==STATE_WALKING || status.state==STATE_PAUSING
        || status.state==STATE_STOPPING || status.state==STATE_FAULT_STOPPING
        || (status.state==STATE_STANDING && status.start_active);
}
static int crawl_driving(void) { return crawl_state() && !posture.active && !posture_goal_pending; }
// Explicit home returns reuse the checked single-leg crawl only after both feet land.
static bool trot_driving(void)
{
    return status.gait==GAIT_TROT && crawl_driving() && !crawl.stopping &&
        !crawl.stop_complete && !crawl_fault_stop;
}
static int grounded_state(void)
{ return status.state==STATE_STANDING || status.state==STATE_SUPPORT_TEST || crawl_state(); }
static int trial_locked(void) { return trial.busy || trial.paused; }

static RequestResult reply(const RequestContext *request, LocoCode code, int accepted=0)
{
    RequestResult r = {};
    r.request_id = request ? request->request_id : 0;
    r.accepted = accepted!=0; r.code = code;
    r.leg = LEG_NONE; r.joint = JOINT_NONE;
    return r;
}

static void finish(LocoCommand command, OperationResult result, LocoCode code)
{
    CommandProgress *p = &status.command[command];
    p->latest.result = result; p->latest.code = code;
    if (result==OP_COMPLETED) p->latest.stage = STAGE_FINISHED;
    p->last_finished = p->latest;
}

static void begin(LocoCommand command, const RequestContext *request, OperationStage stage)
{
    CommandProgress *p = &status.command[command];
    p->latest = {request->request_id,OP_IN_PROGRESS,stage,LOCO_OK};
}

static int all_channels(PwmChannelState state)
{
    for (int l=0; l<LEG_COUNT; l++) for (int j=0; j<JOINT_COUNT; j++)
        if (output_cache.channel[l][j]!=state) return 0;
    return 1;
}

static void refresh_attitude(void)
{
    AttitudeCorrectionStatus *a=&status.attitude;
    a->enabled=configured && config->attitude.enabled;
    a->active=a->enabled && status.floor_confirmed && grounded_state();
    a->recovery_required=a->enabled && status.floor_confirmed && status.state==STATE_FAULT_HOLD;
    a->reference_posture=posture.valid ? posture.current : status.requested_posture;
    a->measured_roll=imu_cache.roll; a->measured_pitch=imu_cache.pitch;
    a->gyro_quality=imu_cache.gyro.quality; a->gyro_sampled_at_us=imu_cache.gyro.sampled_at_us;
    a->reference_epoch=imu_cache.reference_epoch; a->limited=false;
    for (int k=0; k<2; k++) {
        a->correction_rad[k]=attitude.correction[k]; a->p_rad[k]=attitude.p[k];
        a->d_rad[k]=attitude.d[k]; a->i_rad[k]=attitude.integral[k];
        a->limit_flags[k]=attitude.limit_flags[k];
        a->limited=a->limited || attitude.limit_flags[k]!=0;
    }
}

static void refresh_flags(void)
{
    if (!primed) status.pwm_state = PWM_UNKNOWN;
    else if (status.state==STATE_DISABLING_PWM) status.pwm_state = PWM_DISABLING;
    else if (step==PREP_WAIT_ENABLE) status.pwm_state = PWM_ENABLING;
    else if (all_channels(CHANNEL_DISABLED)) status.pwm_state = PWM_DISABLED;
    else if (all_channels(CHANNEL_ENABLED)) status.pwm_state = PWM_ENABLED;
    else status.pwm_state = PWM_PARTIAL;
    refresh_attitude();
    status.ready_for_start = true;
    memset(status.readiness_reason,0,sizeof(status.readiness_reason));
    status.readiness_reason[LOCO_STOPPING] = status.state==STATE_STOPPING || status.state==STATE_FAULT_STOPPING;
    status.readiness_reason[LOCO_TRIAL_BUSY] = trial_locked();
    status.readiness_reason[LOCO_NOT_READY] = status.state!=STATE_STANDING && status.state!=STATE_WALKING && status.state!=STATE_PAUSING;
    if (configured && config->attitude.enabled && status.floor_confirmed) {
        ImuProblemDetails details;
        const uint32_t *epoch=attitude.epoch_known ? &attitude.reference_epoch : NULL;
        LocoCode code=attitude_correction_check(&config->attitude,&imu_cache,last_update_us,epoch,&details);
        if(code!=LOCO_OK) status.readiness_reason[code]=true;
    }
    status.readiness_reason[LOCO_INVALID_CONFIGURATION] = !configured;
    status.readiness_reason[LOCO_NOT_PREPARED] = !status.prepared;
    status.readiness_reason[LOCO_NOT_ON_FLOOR] = !status.floor_confirmed;
    status.readiness_reason[LOCO_PWM_NOT_READY] = status.pwm_state!=PWM_ENABLED;
    status.readiness_reason[LOCO_BLOCKING_FAULT] = status.state==STATE_FAULT_HOLD;
    status.readiness_reason[LOCO_POSTURE_BUSY] = status.floor_confirmed
        && status.command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS;
    for(int c=0;c<LOCO_CODE_COUNT;c++) if(status.readiness_reason[c]) status.ready_for_start=false;
    if(crawl.valid && posture.valid) {
        CrawlStatus *v=&status.crawl;v->valid=status.floor_confirmed;
        v->phase=status.state==STATE_FAULT_HOLD && !trial.paused ? CRAWL_PAUSED : crawl.phase;
        v->returning_nominal=crawl.stopping;v->all_feet_down=crawl.pose.support_mask==15;
        v->swing_leg=LEG_NONE;
        for(int l=0;l<LEG_COUNT;l++) if(!(crawl.pose.support_mask&(1u<<l))) v->swing_leg=(LegId)l;
        bool diagonal=status.gait==GAIT_TROT && (crawl.pose.support_mask==6 || crawl.pose.support_mask==9);
        if (diagonal) v->swing_leg=LEG_NONE; // use both per-leg phase flags
        v->cycle_count=crawl.cycle_count;v->step_count=crawl.step_count;v->heading_rad=posture.heading_rad;
        memcpy(v->reference_xy_W_m,crawl.pose.reference_xy_W_m,sizeof(v->reference_xy_W_m));
        memcpy(v->foot_bottom_W_m,posture.foot_bottom_W_m,sizeof(v->foot_bottom_W_m));
        for(int k=0;k<2;k++) {
            v->body_origin_W_m[k]=posture.body_xy_W_m[k];
            v->support_shift_W_m[k]=posture.body_xy_W_m[k]-crawl.pose.reference_xy_W_m[k];
        }
        v->body_origin_W_m[2]=posture.current.height_m;
        double R_WB[3][3];
        v->predicted_margin_m=NAN;
        if(body_rotation_matrix(posture.heading_rad,status.planned_posture.pitch_rad,status.planned_posture.roll_rad,R_WB)==KINEMATICS_OK
            && support_com(config,v->body_origin_W_m,R_WB,v->estimated_com_W_m)==LOCO_OK && !diagonal)
            support_margin(v->foot_bottom_W_m,crawl.pose.support_mask,v->estimated_com_W_m,&v->predicted_margin_m);
        v->joint_headroom_rad=INFINITY;
        for(int l=0;l<LEG_COUNT;l++) for(int j=0;j<JOINT_COUNT;j++) if(output_cache.commanded[l][j].available) {
            double q=output_cache.commanded[l][j].q_rad;
            const ServoJointLimits *vlim=&config->servos->joint[l][j].limits;
            v->joint_headroom_rad=fmin(v->joint_headroom_rad,fmin(q-vlim->joint_min_rad,vlim->joint_max_rad-q));
        }
    }
    for (int l=0; l<LEG_COUNT; l++) {
        LegPhase phase=trial_has_pose && !(trial_pose.support_mask&(1u<<l)) ? PHASE_SWING : PHASE_STANCE;
        if(crawl.valid && !trial_has_pose) phase=(crawl.pose.support_mask&(1u<<l)) ? PHASE_STANCE : PHASE_SWING;
        LegPhaseStatus *s=&status.leg[l];
        if (s->valid && status.floor_confirmed && s->phase!=phase) {
            s->transition_count++;
            s->lift_off=phase==PHASE_SWING;s->touchdown=phase==PHASE_STANCE;
        }
        s->valid=status.floor_confirmed;s->phase=phase;
    }
}

static void fault(LocoCode code, uint64_t now_us, int leg=-1, int joint=-1)
{
    ProblemStatus *p = &status.problem[code];
    memset(p,0,sizeof(*p));
    p->active = true; p->severity = SEVERITY_FAULT;
    p->response = RESPONSE_HOLDING_TARGETS; p->operator_required = true;
    if (leg>=0 && leg<LEG_COUNT) {
        p->affected_leg[leg] = true;
        if (joint>=0 && joint<JOINT_COUNT) p->affected_joint[leg][joint] = true;
    }
    status.last_fault = {true,code,now_us,*p};
    if (status.command[CMD_PREPARE].latest.result==OP_IN_PROGRESS)
        finish(CMD_PREPARE,OP_FAILED,code);
    if (status.command[CMD_DISABLE_PWM].latest.result==OP_IN_PROGRESS)
        finish(CMD_DISABLE_PWM,OP_FAILED,code);
    if (status.command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS)
        finish(CMD_SET_POSTURE,OP_FAILED,code);
    if (status.command[CMD_STOP].latest.result==OP_IN_PROGRESS) finish(CMD_STOP,OP_FAILED,code);
    status.start_active=false;status.applied_motion={0,0};
    reset_trot();
    crawl.active=crawl.checking=false;crawl_output_pending=crawl_request_pending=0;
    posture_controller_hold(&posture);
    attitude_correction_hold(&attitude,now_us);
    posture_goal_pending = posture_output_pending = control_loss_pending = 0;
    trial_output_pending=0;
    if (trial.busy || trial.paused || status.state==STATE_SUPPORT_TEST) {
        trial.busy=false;trial.paused=true;trial.phase=SUPPORT_PAUSED;trial.result=OP_FAILED;
        trial.last_result=reply(&trial_request,code);trial.last_result.leg=(LegId)leg;trial.last_result.joint=(JointId)joint;
        trial_action=trial_check_action=TRIAL_NONE;trial_checking=0;
    }
    if (code==LOCO_OUTPUT_ERROR) status.planned_posture_valid = false;
    status.state = STATE_FAULT_HOLD;
    step = PREP_IDLE; waiting_output = disable_requested = 0;
    refresh_flags();
}

static void imu_fault(LocoCode code, const ImuProblemDetails *details, uint64_t now_us)
{
    fault(code,now_us);
    status.problem[code].imu=*details;
    status.last_fault.details=status.problem[code];
}

static void update_feedback_warnings(uint64_t now_us)
{
    memset(&status.problem[LOCO_FEEDBACK_INVALID],0,sizeof(ProblemStatus));
    memset(&status.problem[LOCO_FEEDBACK_STALE],0,sizeof(ProblemStatus));
    if (!captured_valid || !configured) return;
    for (int l=0; l<LEG_COUNT; l++) for (int j=0; j<JOINT_COUNT; j++) {
        const AngleMeasurement *m = &feedback_cache.joint[l][j];
        LocoCode code = LOCO_OK;
        if (m->quality!=MEASUREMENT_VALID || !isfinite(m->value_rad)) code = LOCO_FEEDBACK_INVALID;
        else if (m->sampled_at_us>now_us || now_us-m->sampled_at_us>config->initial_feedback_max_age_us)
            code = LOCO_FEEDBACK_STALE;
        if (code==LOCO_OK) continue;
        ProblemStatus *p = &status.problem[code];
        p->active = true; p->severity = SEVERITY_WARNING;
        p->response = status.state==STATE_PREPARING
            || crawl_state() || status.state==STATE_SUPPORT_TEST || (status.state==STATE_STANDING && status.command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS)
            ? RESPONSE_CONTINUING : RESPONSE_HOLDING_TARGETS;
        p->affected_leg[l] = p->affected_joint[l][j] = true;
    }
}

static LocoCode request_check(const RequestContext *request)
{
    if (!request) return LOCO_INVALID_ARGUMENT;
    if (!initialized) return LOCO_NOT_INITIALIZED;
    if (primed && request->now_us<last_update_us) return LOCO_TIMING_ERROR;
    return configured ? LOCO_OK : LOCO_INVALID_CONFIGURATION;
}

//Initialize records only; sensor acquisition and output initialization belong to the app.
LocoCode locomotion_initialize(const LocomotionConfig *settings, uint32_t boot_id)
{
    if (initialized) return LOCO_NOT_ALLOWED;
    initialized = 1; config = settings;
    memset(&status,0,sizeof(status));
    status.boot_id = boot_id; status.gait = GAIT_CRAWL; status.state = STATE_DISABLED;
    configured = config && config->geometry && config->geometry->body_frame_verified && config->servos
        && config->servos->pwm_calibration_frequency_hz==50
        && config->control_period_us>0 && config->max_update_gap_us>=config->control_period_us
        && config->initial_feedback_max_age_us>0
        && isfinite(config->max_joint_speed_rad_s) && config->max_joint_speed_rad_s>0
        && isfinite(config->preparation_min_duration_s) && config->preparation_min_duration_s>0
        && isfinite(config->posture_height_speed_m_s) && config->posture_height_speed_m_s>0
        && isfinite(config->posture_angle_speed_rad_s) && config->posture_angle_speed_rad_s>0
        && isfinite(config->posture_min_duration_s) && config->posture_min_duration_s>0
        && attitude_correction_settings_valid(&config->attitude) && crawl_settings_valid(config);
    if (configured) {
        status.requested_posture = config->initial_posture;
        for (int l=0; l<LEG_COUNT; l++) {
            if (!config->geometry->leg[l].verified) configured = 0;
            for (int k=0; k<2; k++) if (!isfinite(config->nominal_foot_xy_m[l][k])) configured = 0;
        }
    }
    refresh_flags();
    return configured ? LOCO_OK : LOCO_INVALID_CONFIGURATION;
}

//A fresh posture may recover link/IMU holds, never another active fault.
static int can_recover_posture(void)
{
    if (status.state!=STATE_FAULT_HOLD || !status.floor_confirmed || !status.prepared
        || !status.planned_posture_valid) return 0;
    if (!status.problem[LOCO_CONTROL_LINK_LOST].active && !status.problem[LOCO_IMU_INVALID].active
        && !status.problem[LOCO_IMU_STALE].active) return 0;
    for (int c=0; c<LOCO_CODE_COUNT; c++)
        if (c!=LOCO_CONTROL_LINK_LOST && c!=LOCO_IMU_INVALID && c!=LOCO_IMU_STALE && status.problem[c].active && status.problem[c].severity==SEVERITY_FAULT) return 0;
    return all_channels(CHANNEL_ENABLED) && output_cache.progress!=OUTPUT_FAILED
        && output_cache.progress!=OUTPUT_CANCELLED;
}

RequestResult locomotion_set_posture(const RequestContext *request, const PostureCommand *goal)
{
    LocoCode code = request_check(request);
    if (code!=LOCO_OK) return reply(request,code);
    if (trial_locked()) return reply(request,LOCO_TRIAL_BUSY);
    if(crawl.stopping || crawl_request_pending>=2 || status.state==STATE_STOPPING || status.state==STATE_FAULT_STOPPING) return reply(request,LOCO_STOPPING);
    if(crawl.valid && crawl.pose.support_mask!=15) return reply(request,LOCO_NOT_ALLOWED);
    int recover = can_recover_posture();
    RequestResult r;
    if (status.state==STATE_DISABLED) {
        JointAngles q;
        r = standing_calculate_targets(config,goal,&q);
    } else {
        if ((!recover && status.state!=STATE_STANDING) || status.start_active
            || !status.floor_confirmed || !status.prepared) return reply(request,LOCO_NOT_ALLOWED);
        if (!status.planned_posture_valid || !all_channels(CHANNEL_ENABLED)
            || output_cache.progress==OUTPUT_FAILED || output_cache.progress==OUTPUT_CANCELLED)
            return reply(request,LOCO_PWM_NOT_READY);
        if (config->attitude.enabled) {
            ImuProblemDetails details;
            const uint32_t *epoch=(!recover && attitude.epoch_known) ? &attitude.reference_epoch : NULL;
            code=attitude_correction_check(&config->attitude,&imu_cache,request->now_us,epoch,&details);
            if (code!=LOCO_OK) return reply(request,code);
        }
        PostureController checked = posture;
        r = posture_controller_set_target(&checked,config,goal,request->now_us);
    }
    r.request_id = request->request_id;
    if (!r.accepted) return r;
    if (status.command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS)
        finish(CMD_SET_POSTURE,OP_SUPERSEDED,LOCO_OK);
    status.requested_posture = *goal;
    if (status.state==STATE_DISABLED) {
        begin(CMD_SET_POSTURE,request,STAGE_STORED);
        finish(CMD_SET_POSTURE,OP_COMPLETED,LOCO_OK);
    } else {
        if (recover) {
            memset(&status.problem[LOCO_CONTROL_LINK_LOST],0,sizeof(ProblemStatus));
            memset(&status.problem[LOCO_IMU_INVALID],0,sizeof(ProblemStatus));
            memset(&status.problem[LOCO_IMU_STALE],0,sizeof(ProblemStatus));
            attitude_correction_hold(&attitude,request->now_us);
            attitude.reference_epoch=imu_cache.reference_epoch; attitude.epoch_known=1;
        }
        status.state = STATE_STANDING;
        begin(CMD_SET_POSTURE,request,STAGE_ADJUSTING_POSTURE);
        //Replan after any earlier batch is acknowledged, from its actual planned reference.
        posture_goal_pending = 1;
    }
    refresh_flags();
    return r;
}

//Capture each initial mathematical angle once; do not assume common leg height.
RequestResult locomotion_prepare(const RequestContext *request)
{
    LocoCode code = request_check(request);
    if (code!=LOCO_OK) return reply(request,code);
    if (status.state!=STATE_DISABLED) return reply(request,LOCO_NOT_ALLOWED);
    if (!primed || status.pwm_state!=PWM_DISABLED || output_cache.progress==OUTPUT_IN_PROGRESS)
        return reply(request,LOCO_PWM_NOT_READY);
    JointAngles q_s, q_g;
    for (int l=0; l<LEG_COUNT; l++) for (int j=0; j<JOINT_COUNT; j++) {
        const AngleMeasurement *m = &feedback_cache.joint[l][j];
        if (m->quality!=MEASUREMENT_VALID || !isfinite(m->value_rad)) code = LOCO_FEEDBACK_INVALID;
        else if (m->sampled_at_us>request->now_us || request->now_us-m->sampled_at_us>config->initial_feedback_max_age_us)
            code = LOCO_FEEDBACK_STALE;
        if (code!=LOCO_OK) {
            RequestResult r = reply(request,code); r.leg = (LegId)l; r.joint = (JointId)j; return r;
        }
        q_s.q_rad[l][j] = m->value_rad;
    }
    RequestResult r = standing_check_targets(config,&q_s);
    if (r.accepted) r = standing_calculate_targets(config,&status.requested_posture,&q_g);
    r.request_id = request->request_id;
    if (!r.accepted) return r;
    reset_trot();gait_locked=false;
    captured = q_s; destination = q_g; captured_valid = 1;
    memset(&posture,0,sizeof(posture));
    trial_has_pose=0;trial.paused=trial.busy=false;trial.phase=SUPPORT_IDLE;
    memset(&crawl,0,sizeof(crawl));memset(&status.crawl,0,sizeof(status.crawl));
    status.start_active=false;status.applied_motion={0,0};crawl_fault_stop=crawl_request_pending=crawl_output_pending=0;
    attitude_correction_initialize(&attitude,request->now_us);
    step = PREP_ENABLE; waiting_output = 0;
    status.prepared = status.floor_confirmed = false; status.state = STATE_PREPARING;
    status.planned_posture_valid = false;
    begin(CMD_PREPARE,request,STAGE_INITIAL_HOLD);
    refresh_flags();
    return r;
}

RequestResult locomotion_confirm_on_floor(const RequestContext *request)
{
    LocoCode code = request_check(request);
    if (code!=LOCO_OK) return reply(request,code);
    if (status.state!=STATE_WAITING_FOR_FLOOR || !status.prepared || status.pwm_state!=PWM_ENABLED)
        return reply(request,LOCO_NOT_ALLOWED);
    RequestResult r = posture_controller_initialize(&posture,config,&status.requested_posture,request->now_us);
    r.request_id = request->request_id;
    if (!r.accepted) return r;
    status.floor_confirmed = true; status.state = STATE_STANDING;
    crawl_controller_initialize(&crawl,posture.body_xy_W_m,posture.heading_rad,posture.foot_bottom_W_m);
    begin(CMD_CONFIRM_ON_FLOOR,request,STAGE_FINISHED);
    finish(CMD_CONFIRM_ON_FLOOR,OP_COMPLETED,LOCO_OK);
    attitude_correction_initialize(&attitude,request->now_us); last_target_us=request->now_us;
    if (config->attitude.enabled) {
        ImuProblemDetails details;
        code=attitude_correction_check(&config->attitude,&imu_cache,request->now_us,NULL,&details);
        if (code!=LOCO_OK) imu_fault(code,&details,request->now_us);
        else { attitude.reference_epoch=imu_cache.reference_epoch; attitude.epoch_known=1; }
    }
    refresh_flags();
    return reply(request,LOCO_OK,1);
}

//Explicit shutdown remains available even if configuration or preparation failed.
RequestResult locomotion_disable_pwm(const RequestContext *request)
{
    if (!request) return reply(request,LOCO_INVALID_ARGUMENT);
    if (!initialized) return reply(request,LOCO_NOT_INITIALIZED);
    if (status.state==STATE_DISABLED && status.pwm_state==PWM_DISABLED)
        return reply(request,LOCO_ALREADY_DISABLED,1);
    if (status.state==STATE_DISABLING_PWM) return reply(request,LOCO_NOT_ALLOWED);
    if (status.command[CMD_PREPARE].latest.result==OP_IN_PROGRESS)
        finish(CMD_PREPARE,OP_INTERRUPTED,LOCO_OK);
    if (status.command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS)
        finish(CMD_SET_POSTURE,OP_INTERRUPTED,LOCO_OK);
    if(status.command[CMD_STOP].latest.result==OP_IN_PROGRESS) finish(CMD_STOP,OP_INTERRUPTED,LOCO_OK);
    reset_trot();gait_locked=false;
    status.start_active=false;status.applied_motion={0,0};status.crawl.valid=false;
    crawl.active=crawl.checking=crawl.stopping=false;crawl_output_pending=crawl_request_pending=crawl_fault_stop=0;
    posture_controller_hold(&posture);
    attitude_correction_hold(&attitude,request->now_us);
    posture_goal_pending = posture_output_pending = control_loss_pending = 0;
    trial_output_pending=trial_checking=trial_has_pose=0;trial_action=trial_check_action=TRIAL_NONE;
    if (trial.busy || trial.paused) trial.result=OP_INTERRUPTED;
    trial.busy=trial.paused=false;trial.phase=SUPPORT_IDLE;
    step = PREP_IDLE; waiting_output = 0; disable_requested = 1;
    status.prepared = status.floor_confirmed = false; status.state = STATE_DISABLING_PWM;
    status.planned_posture_valid = false;
    begin(CMD_DISABLE_PWM,request,STAGE_DISABLING_PWM);
    refresh_flags();
    return reply(request,LOCO_OK,1);
}

RequestResult locomotion_select_gait(const RequestContext *request, Gait gait)
{
    LocoCode code=request_check(request);if(code!=LOCO_OK) return reply(request,code);
    if(gait!=GAIT_CRAWL && gait!=GAIT_TROT) return reply(request,LOCO_UNSUPPORTED_GAIT);
    if(status.state==STATE_STOPPING || status.state==STATE_FAULT_STOPPING) return reply(request,LOCO_STOPPING);
    if(gait_locked || status.start_active || (status.state!=STATE_STANDING &&
        status.state!=STATE_DISABLED && status.state!=STATE_WAITING_FOR_FLOOR))
        return reply(request,LOCO_NOT_ALLOWED);
    if(posture.active || posture_goal_pending) return reply(request,LOCO_POSTURE_BUSY);
    if(status.state==STATE_STANDING && !crawl_controller_at_nominal(&crawl,config))
        return reply(request,LOCO_NOT_ALLOWED);
    if(trial_locked()) return reply(request,LOCO_TRIAL_BUSY);
    MotionCommand zero={0,0};
    if (gait==GAIT_TROT) {
        RequestResult check=trot_motion_check(config,&zero);
        if (!check.accepted) return reply(request,check.code);
    }
    reset_trot();
    status.trot_slow_frames=status.trot_wait_frames=status.trot_peak_loop_us=status.trot_peak_math_us=0;
    status.trot_settle_us=gait==GAIT_TROT ? (config->trot.overlap_frames-1)*config->control_period_us : 0;
    // Never replay an old gait's speed or an earlier operator's held key.
    status.requested_motion=zero;status.motion_request_valid=false;status.motion_request_id=0;
    status.gait=gait;begin(CMD_SELECT_GAIT,request,STAGE_STORED);finish(CMD_SELECT_GAIT,OP_COMPLETED,LOCO_OK);
    return reply(request,LOCO_OK,1);
}
//Check the next placement before accepting new live motion; runtime checks still apply.
static RequestResult admit_motion(const MotionCommand *motion)
{
    static const LegId order[]={LEG_FR,LEG_RR,LEG_FL,LEG_RL};
    CrawlPose from=crawl.pose;unsigned next=crawl.next_leg;
    if(crawl.active || crawl.checking) {
        from=crawl.plan.to;
        if(crawl.plan.kind==CRAWL_WALK_STEP) next=(next+1)%4;
    }
    CrawlPlan plan;
    RequestResult r=crawl_plan_step(config,&from,&posture.current,attitude.correction,order[next],motion,false,&plan);
    if(!r.accepted) return r;
    PostureCommand corrected=posture.current;
    corrected.roll_rad+=attitude.correction[0];corrected.pitch_rad+=attitude.correction[1];
    double t=0;
    for(int k=0;k<5;k++) {
        for(int point=1;point<=2;point++) {
            CrawlPose pose;CrawlPhase phase;JointAngles q;
            crawl_plan_sample(&plan,t+plan.duration_s[k]*point/2,&pose,&phase);
            r=crawl_pose_check(config,&pose,&corrected,&q,NULL,NULL);
            if(!r.accepted) return r;
        }
        t+=plan.duration_s[k];
    }
    return r;
}
RequestResult locomotion_set_motion(const RequestContext *request, const MotionCommand *motion)
{
    LocoCode code=request_check(request);if(code!=LOCO_OK) return reply(request,code);
    RequestResult r=status.gait==GAIT_TROT ? trot_motion_check(config,motion) : crawl_motion_check(config,motion);
    r.request_id=request->request_id;
    if(!r.accepted) return r;
    if(status.gait==GAIT_CRAWL && status.start_active && (motion->forward_m_s!=0 || motion->yaw_rate_rad_s!=0)) {
        r=admit_motion(motion);r.request_id=request->request_id;
        if(!r.accepted) return r;
    }
    //An accepted zero stays latched through landing, even if a newer pair arrives.
    if(status.start_active && motion->forward_m_s==0 && motion->yaw_rate_rad_s==0) {
        crawl_request_pending=1;status.state=STATE_PAUSING;
    }
    status.requested_motion=*motion;status.motion_request_valid=true;status.motion_request_id=request->request_id;
    begin(CMD_SET_MOTION,request,STAGE_STORED);finish(CMD_SET_MOTION,OP_COMPLETED,LOCO_OK);
    return r;
}
RequestResult locomotion_start(const RequestContext *request)
{
    LocoCode code=request_check(request);if(code!=LOCO_OK) return reply(request,code);
    if(status.state==STATE_STOPPING || status.state==STATE_FAULT_STOPPING) return reply(request,LOCO_STOPPING);
    if(status.start_active) return reply(request,LOCO_ALREADY_ACTIVE,1);
    refresh_flags();if(!status.ready_for_start) return reply(request,LOCO_NOT_READY);
    if(status.requested_motion.forward_m_s!=0 || status.requested_motion.yaw_rate_rad_s!=0) {
        RequestResult r=status.gait==GAIT_TROT ? trot_motion_check(config,&status.requested_motion)
            : admit_motion(&status.requested_motion);
        r.request_id=request->request_id;
        if(!r.accepted) return r;
    }
    if (status.gait==GAIT_TROT && (fabs(imu_cache.roll.value_rad-posture.current.roll_rad)>config->trot.tilt_rad ||
        fabs(imu_cache.pitch.value_rad-posture.current.pitch_rad)>config->trot.tilt_rad))
        return reply(request,LOCO_TROT_TILT);
    gait_locked=true;
    status.start_active=true;crawl.stop_complete=false;crawl_fault_stop=0;trial_has_pose=0;
    begin(CMD_START,request,STAGE_FINISHED);finish(CMD_START,OP_COMPLETED,LOCO_OK);
    refresh_flags();return reply(request,LOCO_OK,1);
}
//Stop also explicitly recovers a known held crawl pose after link/IMU health returns.
RequestResult locomotion_stop(const RequestContext *request)
{
    LocoCode code=request_check(request);if(code!=LOCO_OK) return reply(request,code);
    if(!status.floor_confirmed) return reply(request,LOCO_NOT_ON_FLOOR);
    if(trial_locked()) return reply(request,LOCO_TRIAL_BUSY);
    if(status.state==STATE_STOPPING || status.state==STATE_FAULT_STOPPING) return reply(request,LOCO_ALREADY_STOPPING,1);
    if(!status.planned_posture_valid || !all_channels(CHANNEL_ENABLED) || output_cache.progress==OUTPUT_FAILED
        || output_cache.progress==OUTPUT_CANCELLED) return reply(request,LOCO_PWM_NOT_READY);
    if(!grounded_state() && status.state!=STATE_FAULT_HOLD) return reply(request,LOCO_NOT_ALLOWED);
    if(config->attitude.enabled) {
        ImuProblemDetails details;
        code=attitude_correction_check(&config->attitude,&imu_cache,request->now_us,NULL,&details);
        if(code!=LOCO_OK) return reply(request,code);
    }
    int recover=status.state==STATE_FAULT_HOLD;
    // Do not start a new home sequence on a still-tipped robot.
    if (recover && status.gait==GAIT_TROT &&
        (fabs(imu_cache.roll.value_rad-posture.current.roll_rad)>config->trot.tilt_rad ||
         fabs(imu_cache.pitch.value_rad-posture.current.pitch_rad)>config->trot.tilt_rad))
        return reply(request,LOCO_TROT_TILT);
    status.start_active=false;status.applied_motion={0,0};trial_has_pose=0;crawl_fault_stop=0;
    status.requested_motion={0,0};status.motion_request_valid=false;status.motion_request_id=0;
    begin(CMD_STOP,request,STAGE_LANDING);
    if(!recover && !waiting_output && !posture.active && !posture_goal_pending
        && !crawl.active && !crawl.checking && !crawl.stopping && crawl_controller_at_nominal(&crawl,config)) {
        reset_trot();gait_locked=false;crawl_request_pending=0;status.state=STATE_STANDING;
        finish(CMD_STOP,OP_COMPLETED,LOCO_ALREADY_STOPPED);refresh_flags();return reply(request,LOCO_ALREADY_STOPPED,1);
    }
    if(recover) {
        for(int c=0;c<LOCO_CODE_COUNT;c++) if(status.problem[c].severity==SEVERITY_FAULT)
            memset(&status.problem[c],0,sizeof(ProblemStatus));
        attitude.reference_epoch=imu_cache.reference_epoch;attitude.epoch_known=1;
        attitude_correction_hold(&attitude,request->now_us);
        posture.updated_at_us=last_target_us=request->now_us;
    }
    crawl_request_pending=recover ? 3 : 2;status.state=STATE_STOPPING;
    refresh_flags();return reply(request,LOCO_OK,1);
}

void locomotion_notify_control_loss(uint64_t now_us)
{
    if (trial.busy && trial.paused) control_loss_pending=1;
    if (initialized && status.state==STATE_PREPARING) fault(LOCO_CONTROL_LINK_LOST,now_us);
    else if (initialized && grounded_state()
             && (crawl_state() || config->attitude.enabled || status.command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS))
        control_loss_pending = 1; //First account for any batch already applied by ServoOutput.
}

static void issue(OutputAction action, const JointAngles *targets, uint64_t now_us,
                  ServoOutputInstruction *out)
{
    out->action = action; out->instruction_seq = ++sequence;
    if (targets) out->targets = *targets;
    for (int l=0; l<LEG_COUNT; l++) for (int j=0; j<JOINT_COUNT; j++) out->selected[l][j] = 1;
    waiting_output = 1; awaited_sequence = sequence; sent_at_us = now_us;
}

//Enable trial requests only in the dedicated application; normal Start stays unchanged.
LocoCode locomotion_trial_initialize(LocomotionConfig *shared_settings, const SupportStepTiming *timing)
{
    if (!initialized || !configured) return LOCO_NOT_INITIALIZED;
    if (trial.enabled || shared_settings!=config || !timing
        || !isfinite(timing->raised_hold_s) || timing->raised_hold_s<0
        || timing->preview_intervals<2 || timing->preview_intervals>200
        || !support_step_settings_valid(&config->support)) return LOCO_INVALID_ARGUMENT;
    trial_config=shared_settings;trial_timing=*timing;trial.enabled=true;trial.settings=config->support;trial.all_feet_down=true;
    trial.last_result=reply(NULL,LOCO_OK,1);return LOCO_OK;
}

RequestResult locomotion_trial_set_settings(const RequestContext *request, const SupportShiftSettings *settings,
    const SupportStepTiming *timing)
{
    LocoCode code=request_check(request);
    if (code!=LOCO_OK) return reply(request,code);
    if (!trial.enabled) return reply(request,LOCO_STAGE_UNAVAILABLE);
    if (trial_locked()) return reply(request,LOCO_TRIAL_BUSY);
    if (status.start_active || (status.state!=STATE_DISABLED && status.state!=STATE_WAITING_FOR_FLOOR
        && status.state!=STATE_STANDING) || posture.active || posture_goal_pending)
        return reply(request,LOCO_NOT_ALLOWED);
    if (!support_step_settings_valid(settings) || settings->swing_lift_m<=0 || !timing
        || !isfinite(timing->raised_hold_s) || timing->raised_hold_s<0
        || timing->preview_intervals<2 || timing->preview_intervals>200) return reply(request,LOCO_INVALID_ARGUMENT);
    trial_config->support=*settings;trial.settings=*settings;trial_timing=*timing;return reply(request,LOCO_OK,1);
}

static LocoCode trial_ready(const RequestContext *request, int recover)
{
    LocoCode code=request_check(request);
    if (code!=LOCO_OK) return code;
    if (!trial.enabled) return LOCO_STAGE_UNAVAILABLE;
    if (!status.floor_confirmed || !status.prepared) return LOCO_NOT_ON_FLOOR;
    if (!status.planned_posture_valid || !all_channels(CHANNEL_ENABLED)
        || output_cache.progress==OUTPUT_FAILED || output_cache.progress==OUTPUT_CANCELLED) return LOCO_PWM_NOT_READY;
    if (!config->attitude.enabled) return LOCO_INVALID_CONFIGURATION;
    ImuProblemDetails details;
    const uint32_t *epoch=(!recover && attitude.epoch_known) ? &attitude.reference_epoch : NULL;
    return attitude_correction_check(&config->attitude,&imu_cache,request->now_us,epoch,&details);
}

static RequestResult trial_queue(const RequestContext *request, TrialAction action)
{
    trial_request=*request;trial.request_id=request->request_id;trial_action=action;
    trial.busy=true;trial.result=OP_IN_PROGRESS;trial.phase=SUPPORT_CHECKING;
    trial.checked_samples=trial.total_samples=0;trial.planned_duration_s=trial.preview_min_joint_headroom_rad=0;
    memset(trial.automatic_shift_W_m,0,sizeof(trial.automatic_shift_W_m));
    memcpy(trial.target_body_xy_W_m,posture.body_xy_W_m,sizeof(trial.target_body_xy_W_m));
    trial.last_result=reply(request,LOCO_OK,1);return trial.last_result;
}

//Queue an attempt; the update loop checks it before changing the planned pose.
RequestResult locomotion_trial_begin(const RequestContext *request, LegId leg, SupportStepMode mode, bool execute)
{
    LocoCode code=trial_ready(request,0);
    if (code!=LOCO_OK) return reply(request,code);
    if (trial_locked()) return reply(request,LOCO_TRIAL_BUSY);
    if (status.start_active || status.state!=STATE_STANDING || posture.active || posture_goal_pending) return reply(request,LOCO_NOT_ALLOWED);
    if (leg<LEG_FL || leg>LEG_RR || mode<SUPPORT_SHIFT_ONLY || mode>SUPPORT_SMALL_STEP) return reply(request,LOCO_INVALID_ARGUMENT);
    trial.settings=config->support;trial.leg=leg;trial.mode=mode;trial.preview_only=!execute;
    return trial_queue(request,execute ? TRIAL_RUN : TRIAL_PREVIEW);
}

RequestResult locomotion_trial_stop(const RequestContext *request)
{
    LocoCode code=trial_ready(request,0);
    if (code!=LOCO_OK) return reply(request,code);
    if (trial.paused) return reply(request,LOCO_BLOCKING_FAULT);
    if (!trial.busy) return reply(request,LOCO_ALREADY_STOPPED,1);
    return trial_queue(request,TRIAL_STOP);
}

//Fresh explicit landing after a fault; no old trajectory is resumed.
RequestResult locomotion_trial_recover_land(const RequestContext *request)
{
    LocoCode code=trial_ready(request,1);
    if (code!=LOCO_OK) return reply(request,code);
    if (!trial.paused || trial.busy || status.state!=STATE_FAULT_HOLD) return reply(request,LOCO_NOT_ALLOWED);
    return trial_queue(request,TRIAL_RECOVER);
}

static void trial_finish(RequestResult result, int complete)
{
    result.request_id=trial.request_id;trial.last_result=result;
    trial.busy=false;trial.result=complete ? OP_COMPLETED : OP_FAILED;
    trial.phase=trial.paused ? SUPPORT_PAUSED : SUPPORT_COMPLETE;
    trial_checking=0;trial_action=trial_check_action=TRIAL_NONE;
}

static void trial_capture_pose(void)
{
    memcpy(trial_pose.body_xy_W_m,posture.body_xy_W_m,sizeof(trial_pose.body_xy_W_m));
    memcpy(trial_pose.foot_bottom_W_m,posture.foot_bottom_W_m,sizeof(trial_pose.foot_bottom_W_m));
    if (!trial_has_pose) { trial_pose.support_mask=15;trial_pose.phase=SUPPORT_IDLE; }
    trial_has_pose=1;
}

//One preview sample per call; feedback, IMU and heartbeat run between samples.
static void trial_service(uint64_t now_us)
{
    if (trial_action!=TRIAL_NONE) {
        TrialAction action=trial_action;trial_action=TRIAL_NONE;trial_checking=0;
        trial_capture_pose();
        RequestResult r=reply(&trial_request,LOCO_OK,1);
        if (action==TRIAL_STOP && trial_pose.support_mask==15) {
            if (status.state==STATE_SUPPORT_TEST) status.state=STATE_STANDING;
            trial_finish(r,1);return;
        }
        if (action==TRIAL_RECOVER) {
            //A new landing keeps the currently held reference, never an old attempt's pose.
            trial_motion.reference=posture.current;trial_motion.settings=trial.settings;
            trial_motion.leg=trial.leg;trial_motion.heading_rad=posture.heading_rad;
        }
        if (action==TRIAL_STOP || action==TRIAL_RECOVER)
            support_step_land(&trial_motion,&trial_pose,&trial_checked);
        else r=support_step_begin(config,&trial.settings,&trial_timing,trial.leg,trial.mode,
            &posture.current,posture.body_xy_W_m,posture.heading_rad,posture.foot_bottom_W_m,
            attitude.correction,&trial_checked);
        if (!r.accepted) { trial_finish(r,0);return; }
        trial.reference=trial_checked.reference;
        memcpy(trial.automatic_shift_W_m,trial_checked.shift.automatic_shift_W_m,sizeof(trial.automatic_shift_W_m));
        memcpy(trial.target_body_xy_W_m,trial_checked.shift.body_target_W_m,sizeof(trial.target_body_xy_W_m));
        support_step_preview_begin(&trial_timing,attitude.correction,&trial_preview);
        trial.checked_samples=0;trial.total_samples=trial_preview.total;
        trial.preview_min_joint_headroom_rad=0;trial_checking=1;trial_check_action=action;
    }
    if (!trial_checking) return;
    bool done=false;
    RequestResult r=support_step_preview_next(config,&trial_checked,&trial_preview,&done);
    trial.checked_samples=trial_preview.index;
    trial.preview_min_joint_headroom_rad=isfinite(trial_preview.min_headroom_rad) ? trial_preview.min_headroom_rad : 0;
    if (!r.accepted) {
        //A rejected landing must not restart the interrupted movement.
        if (trial_check_action==TRIAL_STOP) fault(r.code,now_us,r.leg,r.joint);
        trial_finish(r,0);return;
    }
    if (!done) return;
    trial.planned_duration_s=support_step_duration(&trial_checked);trial_checking=0;
    if (trial_check_action==TRIAL_PREVIEW) { trial_finish(r,1);return; }
    RequestContext current={trial.request_id,now_us};
    LocoCode code=trial_ready(&current,trial_check_action==TRIAL_RECOVER);
    if (code!=LOCO_OK) { trial_finish(reply(&current,code),0);return; }
    if (trial_check_action==TRIAL_RECOVER) {
        for (int c=0;c<LOCO_CODE_COUNT;c++) if (status.problem[c].severity==SEVERITY_FAULT)
            memset(&status.problem[c],0,sizeof(ProblemStatus));
        attitude.reference_epoch=imu_cache.reference_epoch;attitude.epoch_known=1;
        attitude_correction_hold(&attitude,now_us);trial.paused=false;
    }
    trial_motion=trial_checked;trial_motion.elapsed_s=0;trial_check_action=TRIAL_NONE;
    posture.updated_at_us=last_target_us=now_us;
    status.state=STATE_SUPPORT_TEST;trial.phase=SUPPORT_SHIFT;
}

void locomotion_trial_get_status(SupportTrialStatus *out)
{
    if (!out) return;
    *out=trial;out->timing=trial_timing;
    if (trial.enabled) out->settings=config->support;
    if (!posture.valid) return;
    out->body_origin_W_m[0]=posture.body_xy_W_m[0];out->body_origin_W_m[1]=posture.body_xy_W_m[1];
    out->body_origin_W_m[2]=posture.current.height_m;
    memcpy(out->foot_bottom_W_m,posture.foot_bottom_W_m,sizeof(out->foot_bottom_W_m));
    out->all_feet_down=!trial_has_pose || trial_pose.support_mask==15;
    double R_WB[3][3],psi=posture.heading_rad,theta=status.planned_posture.pitch_rad,phi=status.planned_posture.roll_rad;
    if (body_rotation_matrix(psi,theta,phi,R_WB)==KINEMATICS_OK
        && support_com(config,out->body_origin_W_m,R_WB,out->estimated_com_W_m)==LOCO_OK)
        support_margin(out->foot_bottom_W_m,trial_has_pose ? trial_pose.support_mask : 15,
            out->estimated_com_W_m,&out->predicted_margin_m);
}

//A rejected walking path may land/return from the held pose; never rewind a target.
static void crawl_failed(RequestResult r,uint64_t now_us)
{
    if(crawl_fault_stop || status.state==STATE_STOPPING || status.state==STATE_FAULT_STOPPING) {
        fault(r.code,now_us,r.leg,r.joint);return;
    }
    fault(r.code,now_us,r.leg,r.joint);
    if(r.code!=LOCO_JOINT_LIMIT && r.code!=LOCO_UNREACHABLE_TARGET && r.code!=LOCO_SHIFT_LIMIT
        && r.code!=LOCO_SUPPORT_MARGIN && r.code!=LOCO_RATE_LIMIT) return;
    crawl_controller_recover(&crawl,config,&posture.current,attitude.correction);
    crawl_fault_stop=1;status.state=STATE_FAULT_STOPPING;
    status.problem[r.code].response=RESPONSE_LANDING_TO_HOLD;
}
// No proportional servo nudges. A persistent tracking discrepancy, a tilted
// body or a long uninterrupted run ends the attempt and requires operator action.
static RequestResult trot_watch(uint64_t now)
{
    const TrotSettings &t=config->trot;
    if (fabs(imu_cache.roll.value_rad-posture.current.roll_rad)>t.tilt_rad ||
        fabs(imu_cache.pitch.value_rad-posture.current.pitch_rad)>t.tilt_rad)
        return reply(NULL,LOCO_TROT_TILT);
    if (!trot_since_us) trot_since_us=now;
    if (now-trot_since_us>=t.max_run_us) return reply(NULL,LOCO_TROT_DURATION);
    for (int l=0;l<LEG_COUNT;l++) for (int j=0;j<JOINT_COUNT;j++) {
        const AngleMeasurement &a=feedback_cache.joint[l][j];
        const ServoAppliedTarget &cmd=output_cache.commanded[l][j];
        uint64_t &since=tracking_bad_since[l][j];
        bool valid=a.quality==MEASUREMENT_VALID && isfinite(a.value_rad) &&
            a.sampled_at_us<=now && now-a.sampled_at_us<=config->initial_feedback_max_age_us;
        if (valid && cmd.available && fabs(a.value_rad-cmd.q_rad)<=t.tracking_error_rad) {
            since=0; continue;
        }
        if (!since) since=now;
        if (now-since>=t.tracking_timeout_us) {
            RequestResult r=reply(NULL,LOCO_TROT_TRACKING);
            r.leg=(LegId)l; r.joint=(JointId)j;
            return r;
        }
    }
    return reply(NULL,LOCO_OK,1);
}

static void service_diagonal(uint64_t now)
{
    if (crawl_request_pending==3) reset_trot(); // controlled recovery from held targets
    crawl_request_pending=0;
    bool home=status.state==STATE_STOPPING;
    bool zero=status.requested_motion.forward_m_s==0 && status.requested_motion.yaw_rate_rad_s==0;
    bool brake=home || status.state==STATE_PAUSING || zero || trot_guard!=LOCO_OK;
    if (!brake || (trot.running && !home && trot_guard==LOCO_OK)) {
        RequestResult safe=trot_watch(now);
        if (!safe.accepted) {
            // Discard the airborne horizontal plan. Only descend vertically, then latch.
            fault(safe.code,now,safe.leg,safe.joint);
            trot_guard=safe.code;
            status.state=STATE_FAULT_STOPPING;status.problem[safe.code].response=RESPONSE_LANDING_TO_HOLD;
            status.requested_motion={0,0};brake=true;
        }
    }
    RequestResult r=trot_service(&trot,config,&crawl.pose,&posture.targets,&posture.current,
        &status.requested_motion,brake);
    if (!r.accepted) {fault(r.code,now,r.leg,r.joint);return;}
    if (trot.running || trot.preview) {
        if (!trot.running) crawl.phase=CRAWL_CHECKING;
        if (!brake) status.state=STATE_WALKING;
        return;
    }
    // Both feet landed and the target batch has been acknowledged.
    crawl.applied_motion=status.applied_motion={0,0};
    crawl.phase=CRAWL_IDLE;
    trot_since_us=0;
    memset(tracking_bad_since,0,sizeof(tracking_bad_since));
    if (trot_guard!=LOCO_OK) {
        status.problem[trot_guard].response=RESPONSE_HOLDING_TARGETS;
        status.state=STATE_FAULT_HOLD;
    } else if (home) {
        reset_trot();
        status.command[CMD_STOP].latest.stage=STAGE_RETURNING_FEET;
        crawl_controller_stop(&crawl,true);
    } else status.state=STATE_STANDING;
}

static RequestResult diagonal_candidate(uint64_t now,double dt,JointAngles *q)
{
    posture_candidate=posture;attitude_candidate=attitude;
    posture_candidate.updated_at_us=attitude_candidate.updated_at_us=now;
    corrected_candidate=posture.current;
    crawl_candidate=crawl;
    crawl_candidate.applied_motion={0,0};
    *q=posture.targets;
    if (trot.running) {
        CrawlPose &p=crawl_candidate.pose;
        const TrotBlock &b=trot.bank[trot.live];
        trot_sample(&trot,&p,q,&crawl_candidate.phase);
        if (b.ticks>b.total) ++status.trot_slow_frames;
        if (trot.tick+1==b.ticks && !b.landing) {
            ++crawl_candidate.step_count;
            if (b.diagonal==1) ++crawl_candidate.cycle_count;
        }
        memcpy(posture_candidate.body_xy_W_m,p.body_xy_W_m,sizeof(p.body_xy_W_m));
        memcpy(posture_candidate.foot_bottom_W_m,p.foot_bottom_W_m,sizeof(p.foot_bottom_W_m));
        posture_candidate.heading_rad=p.heading_rad;
        posture_candidate.targets=*q;
        double dx=p.reference_xy_W_m[0]-crawl.pose.reference_xy_W_m[0];
        double dy=p.reference_xy_W_m[1]-crawl.pose.reference_xy_W_m[1];
        double psi=0.5*(p.heading_rad+crawl.pose.heading_rad);
        crawl_candidate.applied_motion={(dx*cos(psi)+dy*sin(psi))/dt,(p.heading_rad-crawl.pose.heading_rad)/dt};
    } else if (trot.preview) ++status.trot_wait_frames;
    // The preview already solved IK. Check the actual batch against acknowledged
    // output and mapping once more, including any rate-stretched intermediate.
    double bound=fmin(config->trot.joint_rate_rad_s,config->max_joint_speed_rad_s)*dt;
    for (int l=0;l<LEG_COUNT;l++) for (int j=0;j<JOINT_COUNT;j++) {
        const ServoAppliedTarget &cmd=output_cache.commanded[l][j];
        if (!cmd.available || !isfinite(cmd.q_rad)) return reply(NULL,LOCO_OUTPUT_ERROR);
        if (fabs(q->q_rad[l][j]-cmd.q_rad)>bound+1e-10) return reply(NULL,LOCO_RATE_LIMIT);
    }
    return standing_check_targets(config,q);
}

static void crawl_service(uint64_t now_us)
{
    if(!crawl_driving()) return;
    if(trot_driving()) {
        // refresh_flags() already ran after the last output acknowledgement.
        // Recompute expensive geometry only when a visible phase or state changed.
        const LocoState before=status.state;
        const CrawlPhase phase=crawl.phase;
        service_diagonal(now_us);
        if (before!=status.state || phase!=crawl.phase || crawl.stopping) refresh_flags();
        return;
    }
    if(crawl_request_pending) {
        int command=crawl_request_pending;crawl_request_pending=0;
        if(command==3) crawl_controller_recover(&crawl,config,&posture.current,attitude.correction);
        else crawl_controller_stop(&crawl,command==2);
    }
    if(crawl.stop_complete) {
        crawl.stop_complete=false;
        status.state=crawl_fault_stop ? STATE_FAULT_HOLD : STATE_STANDING;
        status.applied_motion={0,0};
        if(status.command[CMD_STOP].latest.result==OP_IN_PROGRESS) {
            finish(CMD_STOP,OP_COMPLETED,LOCO_OK);
            gait_locked=false;reset_trot();
        }
        if(crawl_fault_stop) for(int c=0;c<LOCO_CODE_COUNT;c++) if(status.problem[c].active)
            status.problem[c].response=RESPONSE_HOLDING_TARGETS;
        refresh_flags();return;
    }
    RequestResult r=crawl_controller_service(&crawl,config,&posture.current,attitude.correction,
        &status.requested_motion,status.start_active);
    if(!r.accepted) { crawl_failed(r,now_us);return; }
    if(status.state==STATE_STOPPING || status.state==STATE_FAULT_STOPPING) {
        if(crawl.pose.support_mask==15) status.command[CMD_STOP].latest.stage=STAGE_RETURNING_FEET;
    } else if(crawl.active || crawl.checking) {
        if(status.state!=STATE_PAUSING) status.state=STATE_WALKING;
    } else status.state=STATE_STANDING;
    refresh_flags();
}

//Slow the entire reference/correction step, then validate one complete joint batch.
static RequestResult grounded_candidate(uint64_t now_us, JointAngles *out)
{
    double dt=(now_us-posture.updated_at_us)*1e-6, scale=1;
    RequestResult r={}; r.code=LOCO_TIMING_ERROR; r.leg=LEG_NONE; r.joint=JOINT_NONE;
    if (now_us<=posture.updated_at_us || now_us-posture.updated_at_us>config->max_update_gap_us) return r;
    if (trot_driving()) return diagonal_candidate(now_us,dt,out);
    for (int n=0; n<12; n++) {
        posture_candidate=posture; attitude_candidate=attitude;
        JointAngles q;
        if(crawl_driving()) {
            crawl_candidate=crawl;
            crawl_controller_advance(&crawl_candidate,dt*scale,dt);
            const CrawlPose *p=&crawl_candidate.pose;
            posture_candidate.updated_at_us=now_us;
            memcpy(posture_candidate.body_xy_W_m,p->body_xy_W_m,sizeof(p->body_xy_W_m));
            memcpy(posture_candidate.foot_bottom_W_m,p->foot_bottom_W_m,sizeof(p->foot_bottom_W_m));
            posture_candidate.heading_rad=p->heading_rad;
            r=standing_calculate_targets_at_pose(config,&posture_candidate.current,p->body_xy_W_m,p->heading_rad,p->foot_bottom_W_m,&q);
            if(r.accepted) posture_candidate.targets=q;
        } else if (status.state==STATE_SUPPORT_TEST) {
            trial_candidate=trial_motion;
            if (!trial_checking && trial_action==TRIAL_NONE)
                trial_candidate.elapsed_s=fmin(support_step_duration(&trial_candidate),trial_motion.elapsed_s+dt*scale);
            support_step_sample(&trial_candidate,trial_candidate.elapsed_s,&trial_pose_candidate);
            posture_candidate.current=trial_candidate.reference;posture_candidate.updated_at_us=now_us;
            memcpy(posture_candidate.body_xy_W_m,trial_pose_candidate.body_xy_W_m,sizeof(posture_candidate.body_xy_W_m));
            memcpy(posture_candidate.foot_bottom_W_m,trial_pose_candidate.foot_bottom_W_m,sizeof(posture_candidate.foot_bottom_W_m));
            r=standing_calculate_targets_at_pose(config,&posture_candidate.current,posture_candidate.body_xy_W_m,
                posture_candidate.heading_rad,posture_candidate.foot_bottom_W_m,&q);
            if (r.accepted) posture_candidate.targets=q;
        } else r=posture_controller_sample(&posture_candidate,config,now_us,scale,&q);
        if (r.code==LOCO_RATE_LIMIT) { scale*=0.5;continue; }
        if (!r.accepted) return r;
        corrected_candidate=posture_candidate.current;
        if (config->attitude.enabled) {
            attitude_correction_update(&attitude_candidate,&config->attitude,&posture_candidate.current,
                posture_candidate.velocity,&imu_cache,now_us,scale,&corrected_candidate);
        }
        if(crawl_driving()) {
            r=crawl_pose_check(config,&crawl_candidate.pose,&corrected_candidate,&q,NULL,NULL);
            if(!r.accepted) return r;
        } else if (status.state==STATE_SUPPORT_TEST) {
            r=support_step_check(config,&trial_candidate,&trial_pose_candidate,&corrected_candidate,&q,NULL,NULL);
            if (!r.accepted) return r;
        } else if (config->attitude.enabled) {
            r=standing_calculate_targets_at_pose(config,&corrected_candidate,posture_candidate.body_xy_W_m,
                posture_candidate.heading_rad,posture_candidate.foot_bottom_W_m,&q);
            if (!r.accepted) return r;
        }
        int rate_ok=1;
        double limit=config->max_joint_speed_rad_s;
        double ratio=1;
        for (int l=0; l<LEG_COUNT; l++) for (int j=0; j<JOINT_COUNT; j++) {
            if (!output_cache.commanded[l][j].available || !isfinite(output_cache.commanded[l][j].q_rad)) {
                r.accepted=false; r.code=LOCO_OUTPUT_ERROR; return r;
            }
            double dq=q.q_rad[l][j]-output_cache.commanded[l][j].q_rad;
            if (fabs(dq)>limit*dt+1e-12) {rate_ok=0;ratio=fmin(ratio,limit*dt/fabs(dq));}
        }
        if (rate_ok) { *out=q; return r; }
        //Use the limiting joint's ratio, then recheck the complete nonlinear target.
        scale*=crawl_driving() ? fmin(0.95,0.98*ratio) : 0.5;
    }
    r.accepted=false; r.code=LOCO_RATE_LIMIT; return r;
}

//Advance at most one target batch. Getters and requests never advance this clock.
void locomotion_update(uint64_t now_us, const JointFeedbackSnapshot *feedback,
                       const ImuSnapshot *imu, const ServoOutputReport *output_report,
                       ServoOutputInstruction *out_instruction)
{
    if (!out_instruction) return;
    memset(out_instruction,0,sizeof(*out_instruction));
    if (!initialized || !feedback || !output_report) return;
    feedback_cache = *feedback; output_cache = *output_report;
    if (imu) imu_cache=*imu; else memset(&imu_cache,0,sizeof(imu_cache));
    int bad_gap = configured && primed && (now_us<last_update_us || now_us-last_update_us>config->max_update_gap_us);
    last_update_us = now_us; primed = 1;
    status.timestamp_us = now_us; status.update_seq++;
    for (int l=0;l<LEG_COUNT;l++) status.leg[l].lift_off=status.leg[l].touchdown=false;
    int crawl_boundary_committed=0;
    //An applied batch remains our reference even if loss/timing now interrupts the curve.
    if (posture_output_pending && output_cache.instruction_seq==awaited_sequence
        && output_cache.progress==OUTPUT_COMPLETED && all_channels(CHANNEL_ENABLED)) {
        posture = posture_candidate; attitude=attitude_candidate; posture_output_pending = waiting_output = 0;
        status.planned_posture = corrected_candidate; status.planned_posture_valid = true;
        if(crawl_output_pending) {
            if (trot_output_pending) { trot_commit(&trot);trot_output_pending=false; }
            crawl=crawl_candidate;crawl_output_pending=0;status.applied_motion=crawl.applied_motion;
            crawl_boundary_committed=crawl.phase==CRAWL_BOUNDARY && !crawl.active;
        } else if(crawl.valid) crawl_controller_sync(&crawl,posture.body_xy_W_m,posture.heading_rad,posture.foot_bottom_W_m);
        if (trial_output_pending) {
            trial_motion=trial_candidate;trial_pose=trial_pose_candidate;trial_has_pose=1;trial_output_pending=0;
            if (!trial_checking && trial_action==TRIAL_NONE) trial.phase=trial_pose.phase;
            if (trial_pose.phase==SUPPORT_COMPLETE && !trial_checking && trial_action==TRIAL_NONE
                && !control_loss_pending && !bad_gap) {
                status.state=STATE_STANDING;trial_finish(reply(&trial_request,LOCO_OK,1),1);
            }
        }
        if (!posture.active && !posture_goal_pending && !control_loss_pending && !bad_gap
            && status.command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS)
            finish(CMD_SET_POSTURE,OP_COMPLETED,LOCO_OK);
    }
    refresh_flags(); update_feedback_warnings(now_us);
    if ((status.state==STATE_WAITING_FOR_FLOOR || grounded_state()
         || (status.state==STATE_FAULT_HOLD && status.floor_confirmed && status.planned_posture_valid))
        && (!all_channels(CHANNEL_ENABLED) || output_cache.progress==OUTPUT_FAILED))
        fault(LOCO_OUTPUT_ERROR,now_us,output_cache.result.leg,output_cache.result.joint);
    if (configured && bad_gap && (status.state==STATE_PREPARING
        || (grounded_state() && (crawl_state() || config->attitude.enabled
            || status.command[CMD_SET_POSTURE].latest.result==OP_IN_PROGRESS))))
        fault(LOCO_TIMING_ERROR,now_us);
    if (control_loss_pending) fault(LOCO_CONTROL_LINK_LOST,now_us);
    if (configured && config->attitude.enabled && grounded_state() && status.floor_confirmed) {
        ImuProblemDetails details;
        const uint32_t *epoch=attitude.epoch_known ? &attitude.reference_epoch : NULL;
        LocoCode code=attitude_correction_check(&config->attitude,&imu_cache,now_us,epoch,&details);
        if (code!=LOCO_OK) imu_fault(code,&details,now_us);
    }
    if (disable_requested) {
        disable_requested = 0;
        issue(OUTPUT_DISABLE_PWM,NULL,now_us,out_instruction);
        return;
    }
    if (waiting_output) {
        if (output_cache.instruction_seq==awaited_sequence && output_cache.progress==OUTPUT_COMPLETED) {
            waiting_output = 0;
            if (status.state==STATE_DISABLING_PWM) {
                if (!all_channels(CHANNEL_DISABLED)) { fault(LOCO_OUTPUT_ERROR,now_us); return; }
                finish(CMD_DISABLE_PWM,OP_COMPLETED,LOCO_OK);
                memset(status.problem,0,sizeof(status.problem));
                captured_valid = 0; status.state = STATE_DISABLED; refresh_flags(); return;
            }
            if (!all_channels(CHANNEL_ENABLED)) { fault(LOCO_OUTPUT_ERROR,now_us); return; }
            if (step==PREP_WAIT_ENABLE) {
                standing_begin(config,&captured,&destination,now_us,&transition);
                step = PREP_RAMP; last_target_us = now_us;
                status.command[CMD_PREPARE].latest.stage = STAGE_MOVING_TO_STAND;
                refresh_flags(); return;
            }
            if (step==PREP_WAIT_FINAL) {
                step = PREP_IDLE; status.prepared = true; status.state = STATE_WAITING_FOR_FLOOR;
                status.planned_posture = status.requested_posture; status.planned_posture_valid = true;
                finish(CMD_PREPARE,OP_COMPLETED,LOCO_OK); refresh_flags(); return;
            }
        } else if (output_cache.instruction_seq==awaited_sequence
                   && (output_cache.progress==OUTPUT_FAILED || output_cache.progress==OUTPUT_CANCELLED)) {
            fault(LOCO_OUTPUT_ERROR,now_us,output_cache.result.leg,output_cache.result.joint); return;
        } else {
            if (configured && (now_us<sent_at_us || now_us-sent_at_us>config->max_update_gap_us))
                fault(LOCO_OUTPUT_ERROR,now_us);
            return;
        }
    }
    if (trial.enabled && (grounded_state() || (status.state==STATE_FAULT_HOLD && trial.paused)))
        trial_service(now_us);
    //Return to the caller at a committed landing boundary before scheduling another leg.
    if(crawl_boundary_committed && !control_loss_pending && !bad_gap) { refresh_flags();return; }
    if(crawl_state() && !waiting_output) crawl_service(now_us);
    if (grounded_state() && status.floor_confirmed) {
        if (posture_goal_pending) {
            RequestResult r = posture_controller_set_target(&posture,config,&status.requested_posture,now_us);
            if (!r.accepted) { fault(r.code,now_us,r.leg,r.joint); return; }
            posture_goal_pending = 0; last_target_us = now_us;
            attitude_correction_hold(&attitude,now_us);
            if (!posture.active) finish(CMD_SET_POSTURE,OP_COMPLETED,LOCO_OK);
            refresh_flags(); return;
        }
        if ((!posture.active && !config->attitude.enabled && status.state!=STATE_SUPPORT_TEST && !crawl_state())
            || now_us-last_target_us<config->control_period_us) return;
        JointAngles q;
        RequestResult r = grounded_candidate(now_us,&q);
        if (!r.accepted) {
            if(crawl_driving() && !trot_driving()) crawl_failed(r,now_us);else fault(r.code,now_us,r.leg,r.joint);
            if (trial.paused) { trial.last_result=r;trial.last_result.request_id=trial.request_id; }
            return;
        }
        issue(OUTPUT_SET_TARGETS,&q,now_us,out_instruction);
        crawl_output_pending=crawl_driving();
        trot_output_pending=trot_driving() && trot.running;
        trial_output_pending=status.state==STATE_SUPPORT_TEST;
        posture_output_pending = 1; last_target_us = now_us;
        return;
    }
    if (status.state!=STATE_PREPARING) return;
    if (step==PREP_ENABLE) {
        issue(OUTPUT_ENABLE_HOLD,&captured,now_us,out_instruction);
        step = PREP_WAIT_ENABLE; refresh_flags(); return;
    }
    if (step!=PREP_RAMP || now_us-last_target_us<config->control_period_us) return;
    JointAngles target;
    int finished = standing_update(&transition,now_us,&target);
    RequestResult checked = standing_check_targets(config,&target);
    if (!checked.accepted) { fault(checked.code,now_us,checked.leg,checked.joint); return; }
    issue(OUTPUT_SET_TARGETS,&target,now_us,out_instruction);
    last_target_us = now_us;
    if (finished) step = PREP_WAIT_FINAL;
}

//Return a copy; this does not read sensors, progress preparation or clear faults.
void locomotion_record_timing(uint32_t loop_us,uint32_t math_us)
{
    if (status.gait!=GAIT_TROT || !status.start_active) return;
    if (loop_us>status.trot_peak_loop_us) status.trot_peak_loop_us=loop_us;
    if (math_us>status.trot_peak_math_us) status.trot_peak_math_us=math_us;
}

void locomotion_get_status(LocomotionStatus *out_status) { if (out_status) *out_status = status; }
