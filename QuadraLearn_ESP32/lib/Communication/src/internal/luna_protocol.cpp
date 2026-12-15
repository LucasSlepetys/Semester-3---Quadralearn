/*
 * Production JSON adapter for module "luna".
 * Mirrors lib/Communication/src/internal/odometry_protocol.cpp and matches
 * QuadraLearn_RPi/rpi/esp32_comm/esp32_interface.py _poll_luna().
 *
 * Non-blocking: copies cached snapshot metadata; get_snapshot drains buffered
 * obstacle points via luna_service_take_points() only when quality == VALID.
 * Rounds points_xy_m to 1 mm (3 decimal places) and servo_angle_rad to 4
 * decimal places to stay within the 115200-baud UART bandwidth budget.
 */
#include "luna_protocol.h"
#include "luna_service.h"
#include <math.h>
#include <string.h>

static double round_decimals(double value, double scale)
{
    if (!isfinite(value)) {
        return value;
    }
    double scaled = value * scale;
    if (!isfinite(scaled)) {
        return value;
    }
    double rounded = round(scaled) / scale;
    return (rounded == 0.0) ? 0.0 : rounded;
}

static int add_number(cJSON *obj, const char *name, double value)
{
    cJSON *item = isfinite(value) ? cJSON_CreateNumber(value) : cJSON_CreateNull();
    if (item == NULL) {
        return 0;
    }
    if (!cJSON_AddItemToObject(obj, name, item)) {
        cJSON_Delete(item);
        return 0;
    }
    return 1;
}

static const char *quality_name(MeasurementQuality quality)
{
    static const char *const names[] = {
        "UNAVAILABLE", "VALID", "READ_ERROR", "CONVERSION_ERROR", "INVALID_VALUE"
    };
    return ((unsigned int)quality < (unsigned int)(sizeof(names) / sizeof(*names)))
               ? names[quality]
               : "UNKNOWN";
}

static const char *status_name(LunaServiceStatus status)
{
    static const char *const names[] = {
        "UNINITIALIZED", "OK", "NO_SIGNAL", "IMU_UNAVAILABLE", "HW_ERROR"
    };
    return ((unsigned int)status < (unsigned int)(sizeof(names) / sizeof(*names)))
               ? names[status]
               : "UNKNOWN";
}

static int write_snapshot(cJSON *data,
                          const LunaSnapshot *snap,
                          uint64_t now_us,
                          const LunaPoint *points,
                          uint32_t point_count)
{
    if (!add_number(data, "timestamp_us", (double)now_us)) {
        return 0;
    }
    if (cJSON_AddStringToObject(data, "quality", quality_name(snap->quality)) == NULL) {
        return 0;
    }
    if (cJSON_AddStringToObject(data, "status", status_name(snap->status)) == NULL) {
        return 0;
    }
    if (!add_number(data, "sampled_at_us", (double)snap->sampled_at_us)) {
        return 0;
    }

    int has_valid_age = 0;
    if (snap->quality == MEASUREMENT_VALID && snap->sampled_at_us <= now_us) {
        has_valid_age = 1;
    } else if (snap->quality != MEASUREMENT_UNAVAILABLE &&
               snap->rx_frames_ok > 0U &&
               snap->sampled_at_us <= now_us) {
        has_valid_age = 1;
    }
    if (!add_number(data, "age_us", has_valid_age ? (double)(now_us - snap->sampled_at_us) : NAN)) {
        return 0;
    }

    if (!add_number(data, "servo_angle_rad",
                    round_decimals((double)snap->servo_angle_rad, 10000.0))) {
        return 0;
    }
    if (cJSON_AddBoolToObject(data, "sweeping", snap->sweeping ? 1 : 0) == NULL) {
        return 0;
    }

    cJSON *pts_arr = cJSON_AddArrayToObject(data, "points_xy_m");
    if (pts_arr == NULL) {
        return 0;
    }

    if (snap->quality == MEASUREMENT_VALID && points != NULL) {
        for (uint32_t i = 0U; i < point_count; ++i) {
            if (!isfinite(points[i].x_m) || !isfinite(points[i].y_m)) {
                continue;
            }
            cJSON *pair = cJSON_CreateArray();
            if (pair == NULL) {
                return 0;
            }
            double rx = round_decimals((double)points[i].x_m, 1000.0);
            double ry = round_decimals((double)points[i].y_m, 1000.0);
            cJSON *jx = cJSON_CreateNumber(rx);
            cJSON *jy = cJSON_CreateNumber(ry);
            if (jx == NULL || jy == NULL) {
                cJSON_Delete(jx);
                cJSON_Delete(jy);
                cJSON_Delete(pair);
                return 0;
            }
            if (!cJSON_AddItemToArray(pair, jx)) {
                cJSON_Delete(jx);
                cJSON_Delete(jy);
                cJSON_Delete(pair);
                return 0;
            }
            if (!cJSON_AddItemToArray(pair, jy)) {
                cJSON_Delete(jy);
                cJSON_Delete(pair);
                return 0;
            }
            if (!cJSON_AddItemToArray(pts_arr, pair)) {
                cJSON_Delete(pair);
                return 0;
            }
        }
    }

    return 1;
}

const char *luna_protocol_handle(const char *command,
                                 const cJSON *params,
                                 uint64_t now_us,
                                 cJSON **data)
{
    if (data == NULL) {
        return "COMM_REPLY_ENCODING_FAILED";
    }
    *data = NULL;

    if (command == NULL) {
        return "COMM_UNKNOWN_COMMAND";
    }

    int is_get = (strcmp(command, "get_snapshot") == 0);
    int is_start = (strcmp(command, "start_sweep") == 0);
    int is_stop = (strcmp(command, "stop_sweep") == 0);
    int is_set_angle = (strcmp(command, "set_angle") == 0);

    if (!is_get && !is_start && !is_stop && !is_set_angle) {
        return "COMM_UNKNOWN_COMMAND";
    }
    if (params == NULL || !cJSON_IsObject(params)) {
        return "COMM_BAD_PARAMS";
    }

    if (is_get || is_start || is_stop) {
        if (cJSON_GetArraySize(params) != 0) {
            return "COMM_BAD_PARAMS";
        }
    }

    if (is_start) {
        LunaSnapshot pre;
        luna_service_get_snapshot(&pre);
        if (pre.status == LUNA_SVC_UNINITIALIZED) {
            return "LUNA_NOT_INITIALIZED";
        }
        if (!luna_service_start_sweep()) {
            return "LUNA_HW_ERROR";
        }
    } else if (is_stop) {
        LunaSnapshot pre;
        luna_service_get_snapshot(&pre);
        if (pre.status == LUNA_SVC_UNINITIALIZED) {
            return "LUNA_NOT_INITIALIZED";
        }
        if (!luna_service_stop_sweep()) {
            return "LUNA_HW_ERROR";
        }
    } else if (is_set_angle) {
        const cJSON *angle_item = cJSON_GetObjectItemCaseSensitive(params, "angle_rad");
        if (cJSON_GetArraySize(params) != 1 ||
            !cJSON_IsNumber(angle_item) ||
            !isfinite(angle_item->valuedouble)) {
            return "COMM_BAD_PARAMS";
        }
        float min_rad = 0.0f;
        float max_rad = 0.0f;
        if (!luna_service_get_angle_limits(&min_rad, &max_rad)) {
            LunaSnapshot pre;
            luna_service_get_snapshot(&pre);
            return (pre.status == LUNA_SVC_HW_ERROR) ? "LUNA_HW_ERROR" : "LUNA_NOT_INITIALIZED";
        }
        if (angle_item->valuedouble < (double)min_rad ||
            angle_item->valuedouble > (double)max_rad) {
            return "COMM_BAD_PARAMS";
        }
        if (!luna_service_set_servo_angle((float)angle_item->valuedouble)) {
            return "LUNA_HW_ERROR";
        }
    }

    LunaSnapshot snap;
    luna_service_get_snapshot(&snap);

    const LunaPoint *emit_points = (is_get && snap.quality == MEASUREMENT_VALID) ? snap.points : NULL;
    uint32_t emit_count = (is_get && snap.quality == MEASUREMENT_VALID) ? snap.point_count : 0U;

    *data = cJSON_CreateObject();
    if (*data == NULL || !write_snapshot(*data, &snap, now_us, emit_points, emit_count)) {
        cJSON_Delete(*data);
        *data = NULL;
        return "COMM_REPLY_ENCODING_FAILED";
    }

    /* Drain only after reply encoding succeeded, reusing snap.points to avoid extra stack usage. */
    if (emit_count > 0U) {
        (void)luna_service_take_points(snap.points, emit_count);
    }
    return NULL;
}
