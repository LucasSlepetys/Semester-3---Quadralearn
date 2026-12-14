#ifndef LUNA_TEST_COMMON_H
#define LUNA_TEST_COMMON_H

#include "luna_service.h"
#include "internal/luna_projection.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

extern int g_tests_run;
extern int g_tests_failed;

typedef bool (*LunaTestFn)(void);

void test_run_case(const char *name, LunaTestFn fn);
bool test_assert_impl(bool cond, const char *expr, const char *file, int line);
bool test_assert_near_impl(double actual, double expected, double tol,
                           const char *actual_expr, const char *expected_expr,
                           const char *file, int line);

double test_make_nan(void);
double test_make_inf(void);

/* Helper to build a valid 9-byte TF-Luna packet (optionally corrupting checksum). */
void test_make_tf_luna_packet(uint16_t dist_cm, uint16_t strength, int corrupt_checksum, uint8_t out[9]);

/* Helper to build valid LunaSettings using confirmed free ESP32-S3 pins (10, 13, 14). */
LunaSettings test_make_valid_settings(void);

/* Helper to build a fresh valid IMU snapshot. */
ImuSnapshot test_make_imu(double roll_rad, double pitch_rad, uint64_t sampled_at_us);

/* Helper to build a LocomotionStatus with planned posture height. */
LocomotionStatus test_make_walking(double height_m, bool valid);

/* Hardware mock controls (implemented in mock_luna_hw.cpp). */
void mock_luna_hw_reset(void);
void mock_uart_set_init_fail(int fail);
void mock_uart_push_bytes(const uint8_t *data, uint32_t len);
void mock_uart_push_packet(uint16_t dist_cm, uint16_t strength, int corrupt_checksum);
int mock_uart_is_initialized(void);
uint32_t mock_uart_remaining_bytes(void);
uint32_t mock_uart_last_max_read(void);

void mock_servo_set_init_fail(int fail);
void mock_servo_set_pwm_fail(int fail);
void mock_servo_set_pot_fail(int fail);
void mock_servo_set_pot_v(float voltage_v);
int mock_servo_is_initialized(void);
uint32_t mock_servo_last_pwm_us(void);
uint32_t mock_servo_pwm_write_count(void);
uint32_t mock_servo_pot_read_count(void);

/* Test suites. */
void run_luna_projection_tests(void);
void run_luna_service_tests(void);
void run_luna_protocol_tests(void);
void emit_luna_protocol_wire_samples(void);

#define TEST_ASSERT(cond) \
    if (!test_assert_impl((cond), #cond, __FILE__, __LINE__)) { \
        return false; \
    }

#define TEST_ASSERT_NEAR(actual, expected, tol) \
    if (!test_assert_near_impl((actual), (expected), (tol), #actual, #expected, __FILE__, __LINE__)) { \
        return false; \
    }

#define RUN_TEST(fn) test_run_case(#fn, (fn))

#ifdef __cplusplus
}
#endif

#endif /* LUNA_TEST_COMMON_H */
