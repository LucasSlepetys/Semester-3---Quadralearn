/**
 * @file luna_types.h
 * @brief Public data types for the TF-Luna pan-sweeping LiDAR service.
 *
 * Points are reported in the robot's gravity-leveled body frame
 * (+X forward, +Y left, +Z up) and timestamped on the ESP32 monotonic
 * microsecond clock (esp_timer_get_time()).
 */
#ifndef QUADRALEARN_LUNA_TYPES_H
#define QUADRALEARN_LUNA_TYPES_H

#include <stdint.h>
#include "robot_types.h"

#define LUNA_MAX_POINTS 32

/** @brief Operational state of the TF-Luna LiDAR service. */
typedef enum {
    LUNA_SVC_UNINITIALIZED = 0,   /**< Service has not been initialized with valid settings. */
    LUNA_SVC_OK = 1,              /**< TF-Luna, IMU, and servo hardware are healthy and fresh. */
    LUNA_SVC_NO_SIGNAL = 2,       /**< No valid TF-Luna packet received within max_sensor_age_us. */
    LUNA_SVC_IMU_UNAVAILABLE = 3, /**< TF-Luna is alive, but IMU roll/pitch is invalid or stale. */
    LUNA_SVC_HW_ERROR = 4         /**< UART, LEDC PWM, or ADC hardware initialization/read error. */
} LunaServiceStatus;

/** @brief One projected obstacle point in the gravity-leveled body frame. */
typedef struct {
    float x_m;              /**< Forward coordinate in gravity-leveled body frame [m]. */
    float y_m;              /**< Leftward coordinate in gravity-leveled body frame [m]. */
    uint64_t sampled_at_us; /**< ESP32 monotonic timestamp when this measurement was sampled [us]. */
} LunaPoint;

/**
 * @brief Coherent snapshot copied by luna_service_get_snapshot().
 *
 * Zero-initialized snapshots have quality == MEASUREMENT_UNAVAILABLE and
 * status == LUNA_SVC_UNINITIALIZED; never interpret points when
 * quality != MEASUREMENT_VALID.
 */
typedef struct {
    MeasurementQuality quality;        /**< Measurement validity; independent of downstream poll age. */
    LunaServiceStatus status;          /**< Detailed service status. */
    uint64_t sampled_at_us;            /**< ESP32 timestamp of the latest valid-checksum TF-Luna frame [us]. */
    float servo_angle_rad;             /**< Latest measured pan-servo angle [rad]; NAN if ADC unavailable. */
    int sweeping;                      /**< Non-zero when continuous pan sweep is enabled. */
    uint32_t point_count;              /**< Number of valid points in points[0..point_count-1]. */
    LunaPoint points[LUNA_MAX_POINTS]; /**< Buffered obstacle points, ordered oldest to newest. */
    uint32_t rx_frames_ok;             /**< Cumulative TF-Luna frames passing header and checksum checks. */
    uint32_t rx_checksum_errors;       /**< Cumulative TF-Luna frames rejected due to checksum mismatch. */
} LunaSnapshot;

#endif /* QUADRALEARN_LUNA_TYPES_H */
