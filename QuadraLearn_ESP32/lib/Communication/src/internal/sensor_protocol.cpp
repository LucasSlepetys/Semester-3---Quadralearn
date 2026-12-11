/*
 * Read-only production routes for Feedback, IMU and measured foot positions.
 * Copy shared snapshots; never acquire hardware, advance motion or enable PWM.
 * FK uses the shared geometry and a caller-selected maximum feedback age.
 * Invalid FK inputs return no position; sensor readings retain quality and time.
 */
#include "sensor_protocol.h"
#include "servo_feedback.h"
#include "imu.h"
#include "forward_kinematics.h"
#include <math.h>
#include <string.h>

static const char *const legs[] = {"FL","FR","RL","RR"};
static const char *const joints[] = {"hip_roll","hip_pitch","knee_pitch"};

static void number(cJSON *o, const char *name, double value)
{ cJSON_AddItemToObject(o,name,isfinite(value) ? cJSON_CreateNumber(value) : cJSON_CreateNull()); }

static const char *quality_name(MeasurementQuality quality)
{
    static const char *const names[] = {"UNAVAILABLE","VALID","READ_ERROR","CONVERSION_ERROR","INVALID_VALUE"};
    return (unsigned)quality < sizeof(names)/sizeof(*names) ? names[quality] : "UNKNOWN";
}

//Age belongs to the ESP32 clock, not the Pi clock or the snapshot getter time.
static void measurement(cJSON *o, MeasurementQuality quality, uint64_t sampled_at_us, uint64_t now_us)
{
    cJSON_AddStringToObject(o,"quality",quality_name(quality));
    number(o,"sampled_at_us",(double)sampled_at_us);
    number(o,"age_us",quality!=MEASUREMENT_UNAVAILABLE && sampled_at_us<=now_us
        ? (double)(now_us-sampled_at_us) : NAN);
}

static void angle(cJSON *o, const char *name, const AngleMeasurement *m, uint64_t now_us)
{
    cJSON *v = cJSON_AddObjectToObject(o,name);
    number(v,"value_rad",m->value_rad);
    MeasurementQuality quality = m->quality;
    if (quality==MEASUREMENT_VALID && !isfinite(m->value_rad)) quality=MEASUREMENT_INVALID_VALUE;
    measurement(v,quality,m->sampled_at_us,now_us);
}

static void feedback_data(cJSON *data, uint64_t now_us)
{
    JointFeedbackSnapshot snapshot;
    servo_feedback_get_snapshot(&snapshot);
    cJSON_AddStringToObject(data,"frame","mathematical_joint");
    cJSON *all = cJSON_AddObjectToObject(data,"joint");
    for (int l=0; l<LEG_COUNT; l++) {
        cJSON *leg = cJSON_AddObjectToObject(all,legs[l]);
        for (int j=0; j<JOINT_COUNT; j++) angle(leg,joints[j],&snapshot.joint[l][j],now_us);
    }
}

static void imu_data(cJSON *data, uint64_t now_us)
{
    ImuSnapshot snapshot;
    imu_get_snapshot(&snapshot);
    cJSON_AddStringToObject(data,"frame","B");
    angle(data,"roll",&snapshot.roll,now_us);
    angle(data,"pitch",&snapshot.pitch,now_us);
    angle(data,"yaw",&snapshot.yaw,now_us);
    cJSON *gyro = cJSON_AddObjectToObject(data,"gyro");
    cJSON *xyz = cJSON_AddArrayToObject(gyro,"xyz_rad_s");
    MeasurementQuality quality = snapshot.gyro.quality;
    for (int axis=0; axis<3; axis++) {
        double v = snapshot.gyro.xyz_rad_s[axis];
        cJSON_AddItemToArray(xyz,isfinite(v) ? cJSON_CreateNumber(v) : cJSON_CreateNull());
        if (quality==MEASUREMENT_VALID && !isfinite(v)) quality=MEASUREMENT_INVALID_VALUE;
    }
    measurement(gyro,quality,snapshot.gyro.sampled_at_us,now_us);
    number(data,"reference_epoch",snapshot.reference_epoch);
    number(data,"orientation_accuracy",snapshot.orientation_accuracy);
    number(data,"gyro_accuracy",snapshot.gyro_accuracy);
}

static const char *foot_result(const JointFeedbackSnapshot *snapshot, int leg,
    uint64_t now_us, uint64_t max_age_us, double foot[3], uint64_t *oldest_age_us)
{
    double q[JOINT_COUNT];
    *oldest_age_us = 0;
    for (int j=0; j<JOINT_COUNT; j++) {
        const AngleMeasurement *m = &snapshot->joint[leg][j];
        if (m->quality!=MEASUREMENT_VALID || !isfinite(m->value_rad)) return "FK_FEEDBACK_INVALID";
        if (m->sampled_at_us>now_us) return "FK_FEEDBACK_TIME_INVALID";
        uint64_t age_us = now_us-m->sampled_at_us;
        if (age_us>max_age_us) return "FK_FEEDBACK_STALE";
        if (age_us>*oldest_age_us) *oldest_age_us=age_us;
        q[j]=m->value_rad;
    }
    return leg_foot_position(&ROBOT_GEOMETRY.leg[leg],q,foot) ? "FK_OK" : "FK_CALCULATION_FAILED";
}

static void feet_data(cJSON *data, int selected, uint64_t max_age_us, uint64_t now_us)
{
    JointFeedbackSnapshot snapshot;
    servo_feedback_get_snapshot(&snapshot);
    cJSON_AddStringToObject(data,"frame","B");
    cJSON_AddStringToObject(data,"point","foot_ball_center");
    number(data,"max_age_us",(double)max_age_us);
    cJSON *all = cJSON_AddObjectToObject(data,"feet");
    for (int l=0; l<LEG_COUNT; l++) {
        if (selected!=LEG_NONE && selected!=l) continue;
        double foot[3]; uint64_t age_us;
        const char *code = foot_result(&snapshot,l,now_us,max_age_us,foot,&age_us);
        int valid = strcmp(code,"FK_OK")==0;
        cJSON *leg = cJSON_AddObjectToObject(all,legs[l]);
        cJSON_AddBoolToObject(leg,"valid",valid);
        cJSON_AddStringToObject(leg,"code",code);
        number(leg,"oldest_age_us",valid ? (double)age_us : NAN);
        if (valid) {
            cJSON *p = cJSON_AddObjectToObject(leg,"position_m");
            number(p,"x",foot[0]); number(p,"y",foot[1]); number(p,"z",foot[2]);
        } else cJSON_AddNullToObject(leg,"position_m");
    }
}

//Validate parameters before copying a snapshot or calculating FK.
const char *sensor_protocol_handle(const char *module, const char *command,
    const cJSON *params, uint64_t now_us, cJSON **data)
{
    *data = NULL;
    int fk = strcmp(module,"kinematics")==0;
    if (strcmp(command,fk ? "get_foot_positions" : "get_snapshot")!=0) return "COMM_UNKNOWN_COMMAND";
    int selected = LEG_NONE;
    uint64_t max_age_us = 0;
    int count = cJSON_GetArraySize(params);
    if (fk) {
        const cJSON *age = cJSON_GetObjectItemCaseSensitive(params,"max_age_us");
        const cJSON *leg = cJSON_GetObjectItemCaseSensitive(params,"leg");
        if (count!=(leg ? 2 : 1) || !cJSON_IsNumber(age) || !isfinite(age->valuedouble)
            || age->valuedouble<1 || age->valuedouble>4294967295.0
            || floor(age->valuedouble)!=age->valuedouble) return "COMM_BAD_PARAMS";
        max_age_us=(uint64_t)age->valuedouble;
        if (leg) {
            if (!cJSON_IsString(leg)) return "COMM_BAD_PARAMS";
            for (int l=0; l<LEG_COUNT; l++) if (strcmp(leg->valuestring,legs[l])==0) selected=l;
            if (selected==LEG_NONE) return "COMM_BAD_PARAMS";
        }
    } else if (count!=0) return "COMM_BAD_PARAMS";
    *data=cJSON_CreateObject();
    if (!*data) return "COMM_REPLY_ENCODING_FAILED";
    number(*data,"timestamp_us",(double)now_us);
    if (fk) feet_data(*data,selected,max_age_us,now_us);
    else if (strcmp(module,"feedback")==0) feedback_data(*data,now_us);
    else imu_data(*data,now_us);
    return NULL;
}
