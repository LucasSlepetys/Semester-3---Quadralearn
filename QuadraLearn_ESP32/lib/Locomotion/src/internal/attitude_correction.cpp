/*
 * Grounded body-attitude correction, separate from IMU acquisition.
 * PID adds a limited tilt to the clean reference before shared IK.
 * Callers validate inputs and commit state only after the output acknowledges it.
 */
#include "attitude_correction.h"
#include <math.h>
#include <string.h>

static double bounded(double x, double limit) { return fmax(-limit,fmin(limit,x)); }

int attitude_correction_settings_valid(const AttitudeCorrectionSettings *s)
{
    if (!s || !s->max_imu_age_us) return 0;
    for (int k=0; k<2; k++) {
        const double v[] = {s->kp[k],s->kd_s[k],s->ki_per_s[k],s->max_correction_rad[k],
            s->max_rate_rad_s[k],s->max_integral_rad[k]};
        for (unsigned n=0; n<sizeof(v)/sizeof(v[0]); n++) if (!isfinite(v[n]) || v[n]<0) return 0;
        if (s->max_correction_rad[k]<=0 || s->max_rate_rad_s[k]<=0) return 0;
    }
    return 1;
}

//Validity and freshness are independent from the sensor's accuracy indicator.
LocoCode attitude_correction_check(const AttitudeCorrectionSettings *s, const ImuSnapshot *imu,
    uint64_t now_us, const uint32_t *expected_epoch, ImuProblemDetails *details)
{
    ImuProblemDetails d = {};
    d.maximum_age_us=s->max_imu_age_us;
    if (!imu) { d.stream=IMU_STREAM_ROLL; d.cause=IMU_CAUSE_UNAVAILABLE; }
    else {
        d.reference_epoch=imu->reference_epoch;
        d.expected_epoch=expected_epoch ? *expected_epoch : imu->reference_epoch;
        for (int k=0; k<3 && d.cause==IMU_CAUSE_NONE; k++) {
            const AngleMeasurement *m = k==0 ? &imu->roll : &imu->pitch;
            d.stream=(ImuProblemStream)(IMU_STREAM_ROLL+k);
            d.quality=k<2 ? m->quality : imu->gyro.quality;
            d.sampled_at_us=k<2 ? m->sampled_at_us : imu->gyro.sampled_at_us;
            if (d.quality==MEASUREMENT_UNAVAILABLE) d.cause=IMU_CAUSE_UNAVAILABLE;
            else if (d.quality!=MEASUREMENT_VALID) d.cause=IMU_CAUSE_INVALID;
            else if (k<2 ? !isfinite(m->value_rad) :
                (!isfinite(imu->gyro.xyz_rad_s[0]) || !isfinite(imu->gyro.xyz_rad_s[1]) || !isfinite(imu->gyro.xyz_rad_s[2])))
                d.cause=IMU_CAUSE_NONFINITE;
            else if (d.sampled_at_us>now_us) d.cause=IMU_CAUSE_FUTURE_TIME;
            else if (now_us-d.sampled_at_us>s->max_imu_age_us) d.cause=IMU_CAUSE_STALE;
        }
        if (d.cause==IMU_CAUSE_NONE && expected_epoch && *expected_epoch!=imu->reference_epoch) {
            d.stream=IMU_STREAM_REFERENCE; d.cause=IMU_CAUSE_REFERENCE_CHANGED;
        }
        //ZYX Euler rates are undefined at vertical pitch; this is a numerical guard.
        if (d.cause==IMU_CAUSE_NONE && fabs(cos(imu->pitch.value_rad))<1e-6) {
            d.stream=IMU_STREAM_PITCH; d.cause=IMU_CAUSE_EULER_SINGULARITY;
        }
    }
    if (d.cause==IMU_CAUSE_NONE) d.stream=IMU_STREAM_NONE;
    if (details) *details=d;
    return d.cause==IMU_CAUSE_NONE ? LOCO_OK : (d.cause==IMU_CAUSE_STALE ? LOCO_IMU_STALE : LOCO_IMU_INVALID);
}

void attitude_correction_initialize(AttitudeCorrection *state, uint64_t now_us)
{ memset(state,0,sizeof(*state)); state->updated_at_us=now_us; }

void attitude_correction_hold(AttitudeCorrection *state, uint64_t now_us)
{ state->updated_at_us=now_us; }

void attitude_correction_update(AttitudeCorrection *state, const AttitudeCorrectionSettings *s,
    const PostureCommand *reference, const double reference_rate[3], const ImuSnapshot *imu,
    uint64_t now_us, double progress_scale, PostureCommand *corrected)
{
    double dt=(now_us-state->updated_at_us)*1e-6;
    double phi=imu->roll.value_rad, theta=imu->pitch.value_rad;
    double wx=imu->gyro.xyz_rad_s[0], wy=imu->gyro.xyz_rad_s[1], wz=imu->gyro.xyz_rad_s[2];
    double m[2]={phi,theta}, r[2]={reference->roll_rad,reference->pitch_rad};
    double dm[2]={wx+sin(phi)*tan(theta)*wy+cos(phi)*tan(theta)*wz, cos(phi)*wy-sin(phi)*wz};
    for (int k=0; k<2; k++) {
        double e=r[k]-m[k], dr=reference_rate[k+1];
        double P=s->kp[k]*e, D=s->kd_s[k]*(dr-dm[k]);
        double I=s->ki_per_s[k]==0 ? 0 : state->integral[k];
        double dI=s->ki_per_s[k]*e*dt, trial=bounded(I+dI,s->max_integral_rad[k]);
        int integral_limited=fabs(I+dI)>s->max_integral_rad[k];
        double raw=P+D+trial, aim=bounded(raw,s->max_correction_rad[k]);
        double step=s->max_rate_rad_s[k]*dt*progress_scale, old=state->correction[k];
        double applied=old+bounded(aim-old,step);
        //Do not accumulate into angle/slew/joint saturation; allow unwinding.
        if (progress_scale>=1 && (raw-applied)*dI<=0) I=trial;
        state->limit_flags[k]=0;
        if (integral_limited) state->limit_flags[k]|=ATTITUDE_INTEGRAL_LIMIT;
        raw=P+D+I; aim=bounded(raw,s->max_correction_rad[k]);
        if (fabs(raw)>s->max_correction_rad[k]) state->limit_flags[k]|=ATTITUDE_ANGLE_LIMIT;
        if (fabs(aim-old)>step) state->limit_flags[k]|=ATTITUDE_RATE_LIMIT;
        if (progress_scale<1) state->limit_flags[k]|=ATTITUDE_JOINT_RATE_LIMIT;
        state->correction[k]=old+bounded(aim-old,step);
        state->integral[k]=I; state->p[k]=P; state->d[k]=D;
    }
    *corrected=*reference;
    double phi_r=reference->roll_rad, theta_r=reference->pitch_rad;
    double dphi=state->correction[0], dtheta=state->correction[1];
    corrected->roll_rad=phi_r+dphi; corrected->pitch_rad=theta_r+dtheta;
    state->updated_at_us=now_us; state->reference_epoch=imu->reference_epoch; state->epoch_known=1;
}
