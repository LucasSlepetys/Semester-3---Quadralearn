/**
 * @file luna_service.h
 * @brief Public cooperative C/C++ interface for the TF-Luna pan-sweeping LiDAR service.
 *
 * Calls are serialized in the main cooperative loop (like Feedback, IMU, and Odometry).
 * Update never blocks, never calls delay(), and performs zero heap allocations.
 */
#ifndef QUADRALEARN_LUNA_SERVICE_H
#define QUADRALEARN_LUNA_SERVICE_H

#include <stdint.h>
#include "luna_types.h"
#include "luna_settings.h"
#include "imu.h"
#include "locomotion_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Validate settings and initialize UART1, LEDC PWM, ADC input, and internal state.
 * Starts with sweeping disabled (0) and the pan servo commanded to home (0 rad).
 * @return 1 on success, 0 on invalid settings or hardware setup failure.
 */
int luna_service_initialize(const LunaSettings *settings);

/**
 * @brief Advance cooperative LiDAR acquisition, servo sweep, ADC sampling, and 3D projection.
 * Uses the caller-supplied monotonic ESP32 timestamp now_us; never blocks or allocates.
 */
void luna_service_update(const ImuSnapshot *imu,
                         const LocomotionStatus *walking,
                         uint64_t now_us);

/**
 * @brief Copy the latest cached snapshot without side effects or hardware reads.
 */
void luna_service_get_snapshot(LunaSnapshot *out);

/**
 * @brief Drain up to max_points buffered obstacle points (oldest to newest).
 * Returns the number of points copied (0..max_points); returns 0 when quality != MEASUREMENT_VALID.
 */
uint32_t luna_service_take_points(LunaPoint *out_points, uint32_t max_points);

/**
 * @brief Enable continuous pan-servo sweeping.
 * Resets sweep timing state so the first sweep update after idle never jumps by a large dt.
 * @return 1 on success, 0 if uninitialized.
 */
int luna_service_start_sweep(void);

/**
 * @brief Stop sweeping, reset sweep direction to +1, and command the pan servo to 0 rad (home).
 * @return 1 on success, 0 if uninitialized or PWM write failed.
 */
int luna_service_stop_sweep(void);

/**
 * @brief Stop sweeping and command a specific pan-servo angle [rad] within [-max_arc_rad/2, +max_arc_rad/2].
 * Invalid/out-of-bounds angles are rejected without altering current sweep state.
 * @return 1 on success, 0 if uninitialized, angle invalid/out of bounds, or PWM write failed.
 */
int luna_service_set_servo_angle(float angle_rad);

/**
 * @brief Query configured pan-servo command limits [-max_arc_rad/2, +max_arc_rad/2].
 * @return 1 if initialized and outputs written, 0 if uninitialized or pointers are NULL.
 */
int luna_service_get_angle_limits(float *min_angle_rad, float *max_angle_rad);

#ifdef __cplusplus
}
#endif

#endif /* QUADRALEARN_LUNA_SERVICE_H */
