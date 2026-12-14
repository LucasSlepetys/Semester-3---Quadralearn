/*
 * Host PC native unit test runner for QuadraLearn_ESP32/lib/Luna.
 * Mirrors tests/odometry/test_main.cpp conventions.
 */
#include "test_common.h"
#include <stdlib.h>

int g_tests_run = 0;
int g_tests_failed = 0;

void test_run_case(const char *name, LunaTestFn fn)
{
    ++g_tests_run;
    bool ok = fn();
    if (!ok) {
        ++g_tests_failed;
        printf("[FAIL] %s\n", name);
    } else {
        printf("[PASS] %s\n", name);
    }
}

bool test_assert_impl(bool cond, const char *expr, const char *file, int line)
{
    if (!cond) {
        printf("  Assertion failed at %s:%d: %s\n", file, line, expr);
        return false;
    }
    return true;
}

bool test_assert_near_impl(double actual, double expected, double tol,
                           const char *actual_expr, const char *expected_expr,
                           const char *file, int line)
{
    if (!isfinite(actual) || !isfinite(expected)) {
        printf("  Non-finite value at %s:%d: %s=%.17g, %s=%.17g\n",
               file, line, actual_expr, actual, expected_expr, expected);
        return false;
    }
    double diff = fabs(actual - expected);
    if (diff > tol) {
        printf("  Near-check failed at %s:%d: %s (%.12g) != %s (%.12g), diff=%.12g > tol=%.12g\n",
               file, line, actual_expr, actual, expected_expr, expected, diff, tol);
        return false;
    }
    return true;
}

double test_make_nan(void)
{
    return strtod("NAN", NULL);
}

double test_make_inf(void)
{
    return HUGE_VAL;
}

void test_make_tf_luna_packet(uint16_t dist_cm, uint16_t strength, int corrupt_checksum, uint8_t out[9])
{
    out[0] = 0x59U;
    out[1] = 0x59U;
    out[2] = (uint8_t)(dist_cm & 0xFFU);
    out[3] = (uint8_t)((dist_cm >> 8) & 0xFFU);
    out[4] = (uint8_t)(strength & 0xFFU);
    out[5] = (uint8_t)((strength >> 8) & 0xFFU);
    out[6] = 0x00U;
    out[7] = 0x00U;
    uint8_t sum = 0U;
    for (int i = 0; i < 8; ++i) {
        sum = (uint8_t)(sum + out[i]);
    }
    out[8] = corrupt_checksum ? (uint8_t)(sum ^ 0xFFU) : sum;
}

LunaSettings test_make_valid_settings(void)
{
    LunaSettings s = luna_settings_default();
    /* Confirmed free ESP32-S3-DevKitC-1 N16R8 GPIOs. */
    s.servo_pot_gpio = 10;
    s.uart_rx_gpio = 13;
    s.servo_pwm_gpio = 14;
    return s;
}

ImuSnapshot test_make_imu(double roll_rad, double pitch_rad, uint64_t sampled_at_us)
{
    ImuSnapshot imu;
    memset(&imu, 0, sizeof(imu));
    imu.roll.value_rad = roll_rad;
    imu.roll.quality = MEASUREMENT_VALID;
    imu.roll.sampled_at_us = sampled_at_us;
    imu.pitch.value_rad = pitch_rad;
    imu.pitch.quality = MEASUREMENT_VALID;
    imu.pitch.sampled_at_us = sampled_at_us;
    imu.yaw.value_rad = 0.0;
    imu.yaw.quality = MEASUREMENT_VALID;
    imu.yaw.sampled_at_us = sampled_at_us;
    return imu;
}

LocomotionStatus test_make_walking(double height_m, bool valid)
{
    LocomotionStatus walk;
    memset(&walk, 0, sizeof(walk));
    walk.planned_posture.height_m = height_m;
    walk.planned_posture_valid = valid;
    return walk;
}

int main(int argc, char **argv)
{
    if (argc >= 2 && strcmp(argv[1], "--emit-protocol-samples") == 0) {
        emit_luna_protocol_wire_samples();
        return 0;
    }

    printf("=== Running Luna Native Tests ===\n");

    int failed_before = g_tests_failed;
    printf("\n--- Suite: luna_projection ---\n");
    run_luna_projection_tests();
    printf("luna_projection failures: %d\n", g_tests_failed - failed_before);

    failed_before = g_tests_failed;
    printf("\n--- Suite: luna_service ---\n");
    run_luna_service_tests();
    printf("luna_service failures: %d\n", g_tests_failed - failed_before);

    failed_before = g_tests_failed;
    printf("\n--- Suite: luna_protocol ---\n");
    run_luna_protocol_tests();
    printf("luna_protocol failures: %d\n", g_tests_failed - failed_before);

    printf("\n=== Summary: %d/%d tests passed ===\n",
           g_tests_run - g_tests_failed, g_tests_run);

    return (g_tests_failed == 0) ? 0 : 1;
}
