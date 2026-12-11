/*
 * Shared output service: mathematical q -> servo a -> calibrated pulse width.
 * Check every selected target before changing any output in that instruction.
 * The caller chooses trajectories; this service only applies and reports outputs.
 * Invalid requests preserve accepted work. Hardware faults never auto-disable PWM.
 */
#include "servo_output.h"
#include "internal/servo_pwm.h"
#include <math.h>
#include <string.h>

static const ServoConfiguration *config;
static ServoOutputReport report;
static ServoOutputInstruction pending;
static ServoAppliedTarget prepared[LEG_COUNT][JOINT_COUNT];
static int initialized, hardware_fault;

static ServoOutputResult result(ServoOutputCode code, int leg=-1, int joint=-1)
{
    ServoOutputResult r = {};
    r.code=code; r.leg=leg; r.joint=joint;
    r.requested_q_rad=r.min_q_rad=r.max_q_rad=NAN;
    return r;
}

static void copy_states(void)
{
    for (int l=0;l<LEG_COUNT;l++) for (int j=0;j<JOINT_COUNT;j++)
        report.channel[l][j]=servo_pwm_state(l*JOINT_COUNT+j);
}

static ServoOutputResult convert(int l, int j, double q, ServoAppliedTarget *out)
{
    const ServoJointConfiguration *c=&config->joint[l][j];
    if (!isfinite(q)) return result(OUTPUT_BAD_REQUEST,l,j);
    if (!servo_pwm_pin_usable(l*JOINT_COUNT+j) || !c->limits.available
        || !isfinite(c->limits.joint_min_rad) || !isfinite(c->limits.joint_max_rad)
        || c->limits.joint_min_rad>c->limits.joint_max_rad
        || !isfinite(c->limits.servo_min_deg) || !isfinite(c->limits.servo_max_deg)
        || c->limits.servo_min_deg>c->limits.servo_max_deg)
        return result(OUTPUT_BAD_CONFIGURATION,l,j);
    if (q<c->limits.joint_min_rad || q>c->limits.joint_max_rad) {
        ServoOutputResult r=result(OUTPUT_OUTSIDE_LIMITS,l,j);
        r.requested_q_rad=q; r.min_q_rad=c->limits.joint_min_rad; r.max_q_rad=c->limits.joint_max_rad;
        return r;
    }
    double a, pulse;
    if (servo_angle_from_joint(&c->mapping,q,&a)!=JOINT_MAPPING_OK) return result(OUTPUT_BAD_CONFIGURATION,l,j);
    //Tiny arithmetic tolerance only; do not extend the configured physical interval.
    if (a<c->limits.servo_min_deg-1e-9 || a>c->limits.servo_max_deg+1e-9)
        return result(OUTPUT_BAD_CONFIGURATION,l,j);
    if (!servo_configuration_pulse_from_angle(c,a,config->pwm_calibration_frequency_hz,&pulse))
        return result(OUTPUT_OUTSIDE_TABLE,l,j);
    unsigned int rounded=(unsigned int)lround(pulse);
    if (!rounded || rounded>=20000) return result(OUTPUT_OUTSIDE_TABLE,l,j);
    out->available=1; out->q_rad=q; out->servo_angle_deg=a; out->pulse_us=rounded;
    return result(OUTPUT_OK);
}

ServoOutputResult servo_output_initialize(const ServoConfiguration *configuration,
                                          const int gpio[LEG_COUNT][JOINT_COUNT])
{
    if (initialized) return result(OUTPUT_BUSY); //Initialize once, never reset running outputs.
    config=configuration;
    memset(&report,0,sizeof(report));
    memset(&pending,0,sizeof(pending));
    report.result=result(OUTPUT_OK);
    int ok=servo_pwm_initialize(gpio,config ? config->pwm_calibration_frequency_hz : 0);
    initialized=1; hardware_fault=0;
    copy_states();
    if (!ok) report.result=result(OUTPUT_BAD_CONFIGURATION);
    return report.result;
}

//This check is also used to admit a bench ramp's final destination without writing it.
ServoOutputResult servo_output_check(const ServoOutputInstruction *in)
{
    if (!initialized) return result(OUTPUT_NOT_READY);
    if (!in) return result(OUTPUT_BAD_REQUEST);
    if (in->action==OUTPUT_NO_CHANGE || in->action==OUTPUT_DISABLE_PWM) return result(OUTPUT_OK);
    if (in->action!=OUTPUT_ENABLE_HOLD && in->action!=OUTPUT_SET_TARGETS) return result(OUTPUT_BAD_REQUEST);
    if (report.progress==OUTPUT_IN_PROGRESS) return result(OUTPUT_BUSY);
    if (hardware_fault) return result(OUTPUT_HARDWARE_ERROR);
    if (!config || config->pwm_calibration_frequency_hz!=50) return result(OUTPUT_BAD_CONFIGURATION);
    int count=0;
    for (int l=0;l<LEG_COUNT;l++) for (int j=0;j<JOINT_COUNT;j++) {
        if (in->selected[l][j]!=0 && in->selected[l][j]!=1) return result(OUTPUT_BAD_REQUEST,l,j);
        if (!in->selected[l][j]) continue;
        count++;
        PwmChannelState state=report.channel[l][j];
        if (in->action==OUTPUT_ENABLE_HOLD && state!=CHANNEL_DISABLED) return result(OUTPUT_NOT_DISABLED,l,j);
        if (in->action==OUTPUT_SET_TARGETS && state!=CHANNEL_ENABLED) return result(OUTPUT_NOT_ENABLED,l,j);
        ServoAppliedTarget target;
        ServoOutputResult r=convert(l,j,in->targets.q_rad[l][j],&target);
        if (r.code!=OUTPUT_OK) return r;
    }
    return result(count ? OUTPUT_OK : OUTPUT_BAD_REQUEST);
}

static ServoOutputResult failed(int l, int j)
{
    hardware_fault=1;
    report.progress=OUTPUT_FAILED;
    report.issue[l][j]=OUTPUT_ISSUE_PWM;
    report.result=result(OUTPUT_HARDWARE_ERROR,l,j);
    servo_pwm_cancel_preparation();
    copy_states();
    return report.result;
}

ServoOutputResult servo_output_submit(const ServoOutputInstruction *in, uint64_t now_us)
{
    ServoOutputResult r=servo_output_check(in);
    if (r.code!=OUTPUT_OK || in->action==OUTPUT_NO_CHANGE) return r;
    //Repeated disable does not restart its deadline or erase its original identity.
    if (in->action==OUTPUT_DISABLE_PWM && servo_pwm_disabling()) return result(OUTPUT_BUSY);
    if (in->action!=OUTPUT_DISABLE_PWM) {
        for (int l=0;l<LEG_COUNT;l++) for (int j=0;j<JOINT_COUNT;j++) if (in->selected[l][j]) {
            r=convert(l,j,in->targets.q_rad[l][j],&prepared[l][j]);
            if (r.code!=OUTPUT_OK) return r;
        }
    }
    pending=*in;
    report.instruction_seq=in->instruction_seq;
    report.result=result(OUTPUT_OK);
    report.progress=OUTPUT_IN_PROGRESS;
    if (in->action==OUTPUT_DISABLE_PWM) {
        servo_pwm_begin_disable(now_us);
        return result(OUTPUT_OK);
    }
    for (int l=0;l<LEG_COUNT;l++) for (int j=0;j<JOINT_COUNT;j++) if (in->selected[l][j]) {
        int n=l*JOINT_COUNT+j;
        int ok=in->action==OUTPUT_ENABLE_HOLD
            ? servo_pwm_prepare(n,prepared[l][j].pulse_us,now_us)
            : servo_pwm_write(n,prepared[l][j].pulse_us);
        if (!ok) return failed(l,j);
        if (in->action==OUTPUT_SET_TARGETS) report.commanded[l][j]=prepared[l][j];
    }
    if (in->action==OUTPUT_SET_TARGETS) report.progress=OUTPUT_COMPLETED;
    return result(OUTPUT_OK);
}

void servo_output_update(uint64_t now_us)
{
    if (!initialized) return;
    servo_pwm_update(now_us);
    copy_states();
    if (report.progress!=OUTPUT_IN_PROGRESS) return;
    if (pending.action==OUTPUT_DISABLE_PWM) {
        if (servo_pwm_disabling()) return;
        for (int l=0;l<LEG_COUNT;l++) for (int j=0;j<JOINT_COUNT;j++)
            if (report.channel[l][j]!=CHANNEL_DISABLED) { failed(l,j); return; }
        memset(report.issue,0,sizeof(report.issue));
        hardware_fault=0;
        report.progress=OUTPUT_COMPLETED;
        return;
    }
    if (pending.action!=OUTPUT_ENABLE_HOLD) return;
    for (int l=0;l<LEG_COUNT;l++) for (int j=0;j<JOINT_COUNT;j++)
        if (pending.selected[l][j] && !servo_pwm_ready(l*JOINT_COUNT+j,now_us)) return;
    for (int l=0;l<LEG_COUNT;l++) for (int j=0;j<JOINT_COUNT;j++) if (pending.selected[l][j]) {
        if (!servo_pwm_enable(l*JOINT_COUNT+j)) { failed(l,j); return; }
        report.commanded[l][j]=prepared[l][j];
    }
    copy_states();
    report.progress=OUTPUT_COMPLETED;
}

void servo_output_cancel_pending_enable(void)
{
    if (report.progress!=OUTPUT_IN_PROGRESS || pending.action!=OUTPUT_ENABLE_HOLD) return;
    servo_pwm_cancel_preparation();
    report.progress=OUTPUT_CANCELLED;
}

void servo_output_get_report(ServoOutputReport *out) { if (out) *out=report; }
