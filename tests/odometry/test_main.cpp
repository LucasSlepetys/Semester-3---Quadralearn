#include "test_common.h"
#include <stdlib.h>

int g_tests_run = 0;
int g_tests_failed = 0;

void test_run_case(const char* name, OdomTestFn fn)
{
    bool ok;
    ++g_tests_run;
    ok = fn();
    if (!ok) {
        ++g_tests_failed;
        printf("[FAIL] %s\n", name);
    } else {
        printf("[PASS] %s\n", name);
    }
}

bool test_assert_impl(bool cond, const char* expr, const char* file, int line)
{
    if (!cond) {
        printf("  Assertion failed at %s:%d: %s\n", file, line, expr);
        return false;
    }
    return true;
}

bool test_assert_near_impl(double actual, double expected, double tol,
                           const char* actual_expr, const char* expected_expr,
                           const char* file, int line)
{
    double diff;
    if (!isfinite(actual) || !isfinite(expected)) {
        printf("  Non-finite value at %s:%d: %s=%.17g, %s=%.17g\n",
               file, line, actual_expr, actual, expected_expr, expected);
        return false;
    }
    diff = fabs(actual - expected);
    if (diff > tol) {
        printf("  Near-check failed at %s:%d: %s (%.12g) != %s (%.12g), diff=%.12g > tol=%.12g\n",
               file, line, actual_expr, actual, expected_expr, expected, diff, tol);
        return false;
    }
    return true;
}

OdometryConfig test_make_default_config(void)
{
    OdometryConfig cfg;
    cfg.foot_pos_variance_m2 = 1.0e-4;
    cfg.imu_yaw_process_noise_rad2 = 1.0e-4;
    cfg.yaw_variance_floor_rad2 = 1.0e-5;
    cfg.min_stance_spread = 1.0e-3;
    cfg.slip_residual_threshold_m = 0.03;
    cfg.slip_variance_inflation = 1.0e6;
    return cfg;
}

OdometryInput test_make_nominal_input(double timestamp_s)
{
    OdometryInput in;
    int i;
    memset(&in, 0, sizeof(in));
    in.imu.roll_rad = 0.0;
    in.imu.pitch_rad = 0.0;
    in.imu.yaw_rad = 0.0;
    in.foot_pos_body[LEG_FL] = vec3_make( 0.20,  0.15, -0.25);
    in.foot_pos_body[LEG_FR] = vec3_make( 0.20, -0.15, -0.25);
    in.foot_pos_body[LEG_RL] = vec3_make(-0.20,  0.15, -0.25);
    in.foot_pos_body[LEG_RR] = vec3_make(-0.20, -0.15, -0.25);
    for (i = 0; i < ODOM_NUM_LEGS; ++i) {
        in.leg_state[i] = STANCE;
        in.transition_count[i] = 0U;
    }
    in.timestamp_s = timestamp_s;
    return in;
}

double test_make_nan(void)
{
    return strtod("NAN", NULL);
}

double test_make_inf(void)
{
    return HUGE_VAL;
}

bool test_pose_equal_exact(const PoseSnapshot* a, const PoseSnapshot* b)
{
    if (a == NULL || b == NULL) {
        return false;
    }
    return (a->x == b->x) &&
           (a->y == b->y) &&
           (a->z == b->z) &&
           (a->roll == b->roll) &&
           (a->pitch == b->pitch) &&
           (a->yaw == b->yaw) &&
           (a->timestamp_s == b->timestamp_s);
}

int main(void)
{
    int failed_before;

    printf("=== Running Odometry Native Tests ===\n");

    failed_before = g_tests_failed;
    printf("\n--- Suite: math_transforms ---\n");
    run_math_transforms_tests();
    printf("math_transforms failures: %d\n", g_tests_failed - failed_before);

    failed_before = g_tests_failed;
    printf("\n--- Suite: anchor_manager ---\n");
    run_anchor_manager_tests();
    printf("anchor_manager failures: %d\n", g_tests_failed - failed_before);

    failed_before = g_tests_failed;
    printf("\n--- Suite: yaw_estimator ---\n");
    run_yaw_estimator_tests();
    printf("yaw_estimator failures: %d\n", g_tests_failed - failed_before);

    failed_before = g_tests_failed;
    printf("\n--- Suite: position_estimator ---\n");
    run_position_estimator_tests();
    printf("position_estimator failures: %d\n", g_tests_failed - failed_before);

    failed_before = g_tests_failed;
    printf("\n--- Suite: odometry_coordinator ---\n");
    run_odometry_coordinator_tests();
    printf("odometry_coordinator failures: %d\n", g_tests_failed - failed_before);

    printf("\n=== Summary: %d/%d tests passed ===\n",
           g_tests_run - g_tests_failed, g_tests_run);

    return (g_tests_failed == 0) ? 0 : 1;
}
