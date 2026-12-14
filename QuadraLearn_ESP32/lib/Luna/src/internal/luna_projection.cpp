/*
 * Pure C/C++ math, ring buffers, and TF-Luna binary packet parser for lib/Luna.
 * Zero ESP-IDF or Arduino dependencies; zero heap allocation.
 */
#include "luna_projection.h"
#include <math.h>
#include <string.h>

static const uint8_t TF_LUNA_HEADER_BYTE = 0x59U;

void tf_luna_parser_reset(TfLunaParser *parser)
{
    if (parser == NULL) {
        return;
    }
    memset(parser, 0, sizeof(*parser));
}

TfLunaParseResult tf_luna_parse_byte(TfLunaParser *parser,
                                     uint8_t byte,
                                     float min_range_m,
                                     float max_range_m,
                                     uint16_t min_strength,
                                     uint16_t max_strength,
                                     TfLunaFrame *out_frame)
{
    if (parser == NULL) {
        return TF_LUNA_PARSE_NONE;
    }
    if (parser->idx >= 9U) {
        parser->idx = 0U;
    }

    if (parser->idx == 0U) {
        if (byte == TF_LUNA_HEADER_BYTE) {
            parser->buf[0] = byte;
            parser->idx = 1U;
        }
        return TF_LUNA_PARSE_NONE;
    }

    if (parser->idx == 1U) {
        if (byte == TF_LUNA_HEADER_BYTE) {
            parser->buf[1] = byte;
            parser->idx = 2U;
        } else {
            parser->idx = 0U;
        }
        return TF_LUNA_PARSE_NONE;
    }

    parser->buf[parser->idx] = byte;
    parser->idx++;

    if (parser->idx < 9U) {
        return TF_LUNA_PARSE_NONE;
    }

    uint8_t sum = 0U;
    for (uint8_t i = 0U; i < 8U; ++i) {
        sum = (uint8_t)(sum + parser->buf[i]);
    }

    if (sum != parser->buf[8]) {
        /* Resync cleanly if a real 0x59 0x59 (or trailing 0x59) started inside buf[1..8]. */
        uint8_t new_idx = 0U;
        for (uint8_t pos = 1U; pos <= 7U; ++pos) {
            if (parser->buf[pos] == TF_LUNA_HEADER_BYTE &&
                parser->buf[pos + 1U] == TF_LUNA_HEADER_BYTE) {
                uint8_t rem = (uint8_t)(9U - pos);
                memmove(&parser->buf[0], &parser->buf[pos], rem);
                new_idx = rem;
                break;
            }
        }
        if (new_idx == 0U && parser->buf[8] == TF_LUNA_HEADER_BYTE) {
            parser->buf[0] = TF_LUNA_HEADER_BYTE;
            new_idx = 1U;
        }
        parser->idx = new_idx;
        return TF_LUNA_PARSE_CHECKSUM_ERR;
    }

    uint16_t dist_cm = (uint16_t)parser->buf[2] | (uint16_t)((uint16_t)parser->buf[3] << 8);
    uint16_t strength = (uint16_t)parser->buf[4] | (uint16_t)((uint16_t)parser->buf[5] << 8);
    float dist_m = (float)((double)dist_cm / 100.0);

    parser->idx = 0U;

    if (out_frame != NULL) {
        out_frame->distance_m = dist_m;
        out_frame->strength = strength;
    }

    if (!isfinite(dist_m) ||
        !isfinite(min_range_m) ||
        !isfinite(max_range_m) ||
        dist_m < min_range_m ||
        dist_m > max_range_m ||
        strength < min_strength ||
        strength > max_strength) {
        return TF_LUNA_PARSE_OUT_OF_RANGE;
    }

    return TF_LUNA_PARSE_OK;
}

void luna_angle_history_reset(LunaAngleHistory *history)
{
    if (history == NULL) {
        return;
    }
    memset(history, 0, sizeof(*history));
}

void luna_angle_history_push(LunaAngleHistory *history, uint64_t timestamp_us, float angle_rad)
{
    if (history == NULL || !isfinite(angle_rad)) {
        return;
    }
    if (history->count > (uint32_t)LUNA_ANGLE_HISTORY_CAP) {
        history->count = (uint32_t)LUNA_ANGLE_HISTORY_CAP;
    }
    if (history->count > 0U) {
        uint32_t newest_idx = (history->head + history->count - 1U) % (uint32_t)LUNA_ANGLE_HISTORY_CAP;
        if (timestamp_us < history->samples[newest_idx].timestamp_us) {
            /* Clock went backwards: reset history to preserve monotonic interpolation invariant. */
            history->head = 0U;
            history->count = 0U;
        } else if (timestamp_us == history->samples[newest_idx].timestamp_us) {
            history->samples[newest_idx].angle_rad = angle_rad;
            return;
        }
    }
    if (history->count < (uint32_t)LUNA_ANGLE_HISTORY_CAP) {
        uint32_t idx = (history->head + history->count) % (uint32_t)LUNA_ANGLE_HISTORY_CAP;
        history->samples[idx].timestamp_us = timestamp_us;
        history->samples[idx].angle_rad = angle_rad;
        history->count++;
    } else {
        history->samples[history->head].timestamp_us = timestamp_us;
        history->samples[history->head].angle_rad = angle_rad;
        history->head = (history->head + 1U) % (uint32_t)LUNA_ANGLE_HISTORY_CAP;
    }
}

int luna_angle_history_interpolate(const LunaAngleHistory *history,
                                   uint64_t target_time_us,
                                   float *out_angle_rad)
{
    if (history == NULL || out_angle_rad == NULL || history->count == 0U) {
        return 0;
    }

    uint32_t count = history->count;
    if (count > (uint32_t)LUNA_ANGLE_HISTORY_CAP) {
        count = (uint32_t)LUNA_ANGLE_HISTORY_CAP;
    }

    const LunaAngleSample *oldest = &history->samples[history->head % (uint32_t)LUNA_ANGLE_HISTORY_CAP];
    const LunaAngleSample *newest =
        &history->samples[(history->head + count - 1U) % (uint32_t)LUNA_ANGLE_HISTORY_CAP];

    if (count == 1U || target_time_us <= oldest->timestamp_us) {
        *out_angle_rad = oldest->angle_rad;
        return 1;
    }
    if (target_time_us >= newest->timestamp_us) {
        *out_angle_rad = newest->angle_rad;
        return 1;
    }

    for (uint32_t i = count - 1U; i > 0U; --i) {
        const LunaAngleSample *s0 =
            &history->samples[(history->head + i - 1U) % (uint32_t)LUNA_ANGLE_HISTORY_CAP];
        const LunaAngleSample *s1 =
            &history->samples[(history->head + i) % (uint32_t)LUNA_ANGLE_HISTORY_CAP];
        if (target_time_us >= s0->timestamp_us && target_time_us <= s1->timestamp_us) {
            uint64_t span = s1->timestamp_us - s0->timestamp_us;
            if (span == 0ULL) {
                *out_angle_rad = s1->angle_rad;
                return 1;
            }
            double frac = (double)(target_time_us - s0->timestamp_us) / (double)span;
            double interp = (double)s0->angle_rad + frac * ((double)s1->angle_rad - (double)s0->angle_rad);
            *out_angle_rad = (float)interp;
            return 1;
        }
    }

    *out_angle_rad = newest->angle_rad;
    return 1;
}

void luna_point_buffer_clear(LunaPointBuffer *buf)
{
    if (buf == NULL) {
        return;
    }
    buf->head = 0U;
    buf->count = 0U;
}

void luna_point_buffer_push(LunaPointBuffer *buf, const LunaPoint *pt)
{
    if (buf == NULL || pt == NULL || !isfinite(pt->x_m) || !isfinite(pt->y_m)) {
        return;
    }
    if (buf->count < (uint32_t)LUNA_MAX_POINTS) {
        uint32_t idx = (buf->head + buf->count) % (uint32_t)LUNA_MAX_POINTS;
        buf->items[idx] = *pt;
        buf->count++;
    } else {
        buf->items[buf->head] = *pt;
        buf->head = (buf->head + 1U) % (uint32_t)LUNA_MAX_POINTS;
    }
}

uint32_t luna_point_buffer_copy(const LunaPointBuffer *buf, LunaPoint *out, uint32_t max_points)
{
    if (buf == NULL || out == NULL || max_points == 0U || buf->count == 0U) {
        return 0U;
    }
    uint32_t avail = buf->count;
    if (avail > (uint32_t)LUNA_MAX_POINTS) {
        avail = (uint32_t)LUNA_MAX_POINTS;
    }
    uint32_t n = (avail < max_points) ? avail : max_points;
    for (uint32_t i = 0U; i < n; ++i) {
        out[i] = buf->items[(buf->head + i) % (uint32_t)LUNA_MAX_POINTS];
    }
    return n;
}

uint32_t luna_point_buffer_take(LunaPointBuffer *buf, LunaPoint *out, uint32_t max_points)
{
    if (buf == NULL || out == NULL || max_points == 0U || buf->count == 0U) {
        return 0U;
    }
    uint32_t n = luna_point_buffer_copy(buf, out, max_points);
    if (n >= buf->count) {
        buf->head = 0U;
        buf->count = 0U;
    } else {
        buf->head = (buf->head + n) % (uint32_t)LUNA_MAX_POINTS;
        buf->count -= n;
    }
    return n;
}

void luna_point_buffer_expire(LunaPointBuffer *buf, uint64_t now_us, uint64_t max_age_us)
{
    if (buf == NULL || buf->count == 0U) {
        return;
    }
    if (buf->count > (uint32_t)LUNA_MAX_POINTS) {
        buf->count = (uint32_t)LUNA_MAX_POINTS;
    }
    while (buf->count > 0U) {
        const LunaPoint *front = &buf->items[buf->head % (uint32_t)LUNA_MAX_POINTS];
        if (front->sampled_at_us > now_us || (now_us - front->sampled_at_us) > max_age_us) {
            buf->head = (buf->head + 1U) % (uint32_t)LUNA_MAX_POINTS;
            buf->count--;
        } else {
            break;
        }
    }
    if (buf->count == 0U) {
        buf->head = 0U;
    }
}

int luna_project_point(const LunaSettings *settings,
                       float dist_m,
                       float servo_angle_rad,
                       float body_roll_rad,
                       float body_pitch_rad,
                       float body_height_m,
                       float *out_x_m,
                       float *out_y_m,
                       float *out_z_m)
{
    if (settings == NULL || out_x_m == NULL || out_y_m == NULL) {
        return 0;
    }
    if (!isfinite(dist_m) ||
        dist_m < 0.0f ||
        !isfinite(servo_angle_rad) ||
        !isfinite(body_roll_rad) ||
        !isfinite(body_pitch_rad) ||
        !isfinite(body_height_m) ||
        !isfinite(settings->mount_x_m) ||
        !isfinite(settings->mount_y_m) ||
        !isfinite(settings->mount_z_m) ||
        !isfinite(settings->mount_pitch_rad) ||
        !isfinite(settings->axis_offset_x_m) ||
        !isfinite(settings->axis_offset_z_m) ||
        !isfinite(settings->range_offset_m) ||
        !isfinite(settings->floor_margin_m)) {
        return 0;
    }

    /* 1. Sensor ray in pan-head frame (positive servo_angle_rad turns toward +Y left). */
    float r = dist_m + settings->range_offset_m + settings->axis_offset_x_m;
    float rx = r * cosf(servo_angle_rad);
    float ry = r * sinf(servo_angle_rad);
    float rz = settings->axis_offset_z_m;

    /* 2. Fixed mount pitch Ry(phi_m) and translation into body frame B. */
    float cm = cosf(settings->mount_pitch_rad);
    float sm = sinf(settings->mount_pitch_rad);
    float xb = settings->mount_x_m + rx * cm + rz * sm;
    float yb = settings->mount_y_m + ry;
    float zb = settings->mount_z_m - rx * sm + rz * cm;

    /* 3. Gravity leveling R_tilt = Ry(pitch) * Rx(roll), matching imu.cpp & math_transforms.cpp. */
    float cr = cosf(body_roll_rad);
    float sr = sinf(body_roll_rad);
    float y1 = yb * cr - zb * sr;
    float z1 = yb * sr + zb * cr;

    float cp = cosf(body_pitch_rad);
    float sp = sinf(body_pitch_rad);
    float x_level = xb * cp + z1 * sp;
    float y_level = y1;
    float z_level = -xb * sp + z1 * cp;

    if (!isfinite(x_level) || !isfinite(y_level) || !isfinite(z_level)) {
        return 0;
    }

    /* 4. Reject ground/floor returns. */
    if ((z_level + body_height_m) <= settings->floor_margin_m) {
        return 0;
    }

    *out_x_m = x_level;
    *out_y_m = y_level;
    if (out_z_m != NULL) {
        *out_z_m = z_level;
    }
    return 1;
}
