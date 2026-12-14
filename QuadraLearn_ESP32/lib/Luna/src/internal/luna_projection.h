/**
 * @file luna_projection.h
 * @brief Pure C/C++ TF-Luna frame parser, angle history ring buffer, point buffer, and 3D projection.
 *
 * Zero ESP-IDF or Arduino dependencies; shared identically between ESP32 firmware and host unit tests.
 */
#ifndef QUADRALEARN_LUNA_PROJECTION_H
#define QUADRALEARN_LUNA_PROJECTION_H

#include <stdint.h>
#include "luna_types.h"
#include "luna_settings.h"

#define LUNA_ANGLE_HISTORY_CAP 20

/** @brief Result of feeding one UART RX byte into tf_luna_parse_byte(). */
typedef enum {
    TF_LUNA_PARSE_NONE = 0,         /**< Packet incomplete; continue feeding bytes. */
    TF_LUNA_PARSE_OK = 1,           /**< Valid header+checksum AND distance & strength within acceptance bounds. */
    TF_LUNA_PARSE_OUT_OF_RANGE = 2, /**< Valid header+checksum (sensor alive), but range or strength out of bounds. */
    TF_LUNA_PARSE_CHECKSUM_ERR = 3  /**< Header 0x59 0x59 matched, but 8-byte checksum mismatched. */
} TfLunaParseResult;

/** @brief Decoded fields of a checksum-verified 9-byte TF-Luna packet. */
typedef struct {
    float distance_m;  /**< Raw decoded distance [m] (dist_cm * 0.01f). */
    uint16_t strength; /**< Raw decoded signal strength (0..65535). */
} TfLunaFrame;

/** @brief Stateful byte-by-byte parser for the TF-Luna 9-byte binary protocol. */
typedef struct {
    uint8_t buf[9];
    uint8_t idx;
} TfLunaParser;

/** @brief One timestamped pan-servo potentiometer angle sample. */
typedef struct {
    uint64_t timestamp_us;
    float angle_rad;
} LunaAngleSample;

/** @brief Fixed 20-slot ring buffer of pan-servo angle history (oldest at head). */
typedef struct {
    LunaAngleSample samples[LUNA_ANGLE_HISTORY_CAP];
    uint32_t head;
    uint32_t count;
} LunaAngleHistory;

/** @brief Fixed LUNA_MAX_POINTS ring buffer of projected obstacle points (oldest at head). */
typedef struct {
    LunaPoint items[LUNA_MAX_POINTS];
    uint32_t head;
    uint32_t count;
} LunaPointBuffer;

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Reset parser byte-synchronization state. */
void tf_luna_parser_reset(TfLunaParser *parser);

/**
 * @brief Feed one received UART byte into the 9-byte TF-Luna frame parser.
 *
 * Any 9-byte packet passing 0x59 0x59 header and 8-byte checksum verification
 * populates out_frame and returns either TF_LUNA_PARSE_OK (when distance and
 * strength are within [min_range_m, max_range_m] and [min_strength, max_strength])
 * or TF_LUNA_PARSE_OUT_OF_RANGE (proving sensor liveness in open space/saturation).
 */
TfLunaParseResult tf_luna_parse_byte(TfLunaParser *parser,
                                     uint8_t byte,
                                     float min_range_m,
                                     float max_range_m,
                                     uint16_t min_strength,
                                     uint16_t max_strength,
                                     TfLunaFrame *out_frame);

/** @brief Clear angle history ring buffer. */
void luna_angle_history_reset(LunaAngleHistory *history);

/** @brief Push a finite timestamped pan angle sample, overwriting the oldest when full. */
void luna_angle_history_push(LunaAngleHistory *history, uint64_t timestamp_us, float angle_rad);

/**
 * @brief Linearly interpolate pan-servo angle at target_time_us (overflow-safe uint64_t math).
 * Clamps to oldest/newest sample outside the recorded span.
 * @return 1 on success, 0 if history is empty or pointers are NULL.
 */
int luna_angle_history_interpolate(const LunaAngleHistory *history,
                                   uint64_t target_time_us,
                                   float *out_angle_rad);

/** @brief Clear buffered obstacle points. */
void luna_point_buffer_clear(LunaPointBuffer *buf);

/** @brief Push one finite obstacle point, overwriting the oldest when full. */
void luna_point_buffer_push(LunaPointBuffer *buf, const LunaPoint *pt);

/** @brief Non-destructively copy up to max_points (oldest to newest). */
uint32_t luna_point_buffer_copy(const LunaPointBuffer *buf, LunaPoint *out, uint32_t max_points);

/** @brief Drain up to max_points from the front of the buffer (oldest to newest). */
uint32_t luna_point_buffer_take(LunaPointBuffer *buf, LunaPoint *out, uint32_t max_points);

/** @brief Evict buffered points older than max_age_us relative to now_us (or with future timestamps). */
void luna_point_buffer_expire(LunaPointBuffer *buf, uint64_t now_us, uint64_t max_age_us);

/**
 * @brief Project a TF-Luna range measurement into the gravity-leveled body frame and reject floor hits.
 *
 * Applies sensor ray offsets, fixed mount pitch Ry(mount_pitch_rad), body-frame translation,
 * and gravity-leveling rotation R_tilt = Ry(body_pitch_rad) * Rx(body_roll_rad).
 * Rejects non-finite inputs/outputs and points with z_level + body_height_m <= floor_margin_m.
 *
 * @param out_z_m Optional output receiving gravity-leveled Z [m] when accepted (may be NULL).
 * @return 1 if accepted as an obstacle point, 0 if rejected (floor or invalid/non-finite).
 */
int luna_project_point(const LunaSettings *settings,
                       float dist_m,
                       float servo_angle_rad,
                       float body_roll_rad,
                       float body_pitch_rad,
                       float body_height_m,
                       float *out_x_m,
                       float *out_y_m,
                       float *out_z_m);

#ifdef __cplusplus
}
#endif

#endif /* QUADRALEARN_LUNA_PROJECTION_H */
