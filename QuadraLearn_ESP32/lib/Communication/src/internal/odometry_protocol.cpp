/*
 * Production JSON adapter for Odometry.
 * Mirrors sensor_protocol.cpp: validates empty params, copies cached snapshots,
 * never reads UART or waits for hardware.
 */
#include "odometry_protocol.h"
#include "odometry_service.h"
#include <math.h>
#include <string.h>

static void number(cJSON *o, const char *name, double value)
{
    cJSON_AddItemToObject(o, name, isfinite(value) ? cJSON_CreateNumber(value) : cJSON_CreateNull());
}

static const char *quality_name(MeasurementQuality quality)
{
    static const char *const names[] = {
        "UNAVAILABLE", "VALID", "READ_ERROR", "CONVERSION_ERROR", "INVALID_VALUE"};
    return (unsigned)quality < sizeof(names) / sizeof(*names) ? names[quality] : "UNKNOWN";
}

static const char *status_name(OdometryServiceStatus status)
{
    static const char *const names[] = {
        "UNINITIALIZED", "WAITING_FOR_FLOOR", "OK", "INSUFFICIENT_STANCE_LEGS", "INVALID_INPUT"};
    return (unsigned)status < sizeof(names) / sizeof(*names) ? names[status] : "UNKNOWN";
}

static int write_snapshot(cJSON *data, const OdometrySnapshot *s, uint64_t now_us)
{
    int valid = (s->quality == MEASUREMENT_VALID) && isfinite(s->x_m) && isfinite(s->y_m) && isfinite(s->z_m) && isfinite(s->roll_rad) && isfinite(s->pitch_rad) && isfinite(s->yaw_rad);
    MeasurementQuality q = s->quality;
    if (q == MEASUREMENT_VALID && !valid)
        q = MEASUREMENT_INVALID_VALUE;

    number(data, "timestamp_us", (double)now_us);
    cJSON_AddStringToObject(data, "frame", "O");
    cJSON_AddStringToObject(data, "point", "foot_ball_center");
    cJSON_AddStringToObject(data, "quality", quality_name(q));
    cJSON_AddStringToObject(data, "status", status_name(s->status));
    number(data, "reset_epoch", (double)s->reset_epoch);
    number(data, "sampled_at_us", (double)s->sampled_at_us);
    number(data, "age_us",
           (q != MEASUREMENT_UNAVAILABLE && s->sampled_at_us <= now_us)
               ? (double)(now_us - s->sampled_at_us)
               : NAN);

    if (valid)
    {
        cJSON *pose = cJSON_AddObjectToObject(data, "pose");
        if (!pose)
            return 0;
        number(pose, "x_m", s->x_m);
        number(pose, "y_m", s->y_m);
        number(pose, "z_m", s->z_m);
        number(pose, "roll_rad", s->roll_rad);
        number(pose, "pitch_rad", s->pitch_rad);
        number(pose, "yaw_rad", s->yaw_rad);
    }
    else
    {
        cJSON_AddNullToObject(data, "pose");
    }
    return 1;
}

const char *odometry_protocol_handle(const char *command,
                                     const cJSON *params,
                                     uint64_t now_us,
                                     cJSON **data)
{
    *data = NULL;
    int is_get = strcmp(command, "get_snapshot") == 0;
    int is_reset = strcmp(command, "reset") == 0;
    if (!is_get && !is_reset)
        return "COMM_UNKNOWN_COMMAND";
    if (cJSON_GetArraySize(params) != 0)
        return "COMM_BAD_PARAMS";

    if (is_reset)
    {
        OdometryResetResult res = odometry_service_reset(now_us);
        if (res == ODOM_RESET_NOT_ON_FLOOR)
            return "ODOM_NOT_ON_FLOOR";
        if (res == ODOM_RESET_SENSORS_UNAVAILABLE)
            return "ODOM_SENSORS_UNAVAILABLE";
        if (res != ODOM_RESET_OK)
            return "ODOM_RESET_FAILED";
    }

    OdometrySnapshot snap;
    odometry_service_get_snapshot(&snap);

    *data = cJSON_CreateObject();
    if (!*data || !write_snapshot(*data, &snap, now_us))
    {
        cJSON_Delete(*data);
        *data = NULL;
        return "COMM_REPLY_ENCODING_FAILED";
    }
    return NULL;
}