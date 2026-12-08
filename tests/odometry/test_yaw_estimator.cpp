#include "test_common.h"
#include "yaw_estimator/yaw_estimator.h"

static void build_rotated_stance_geometry(double true_yaw,
                                          Vec3 body_offset,
                                          Vec3 anchors_out[ODOM_NUM_LEGS],
                                          Vec3 leveled_out[ODOM_NUM_LEGS])
{
    Mat3 rz = mat3_r_z(true_yaw);
    int i;
    leveled_out[LEG_FL] = vec3_make( 0.20,  0.15, -0.25);
    leveled_out[LEG_FR] = vec3_make( 0.20, -0.15, -0.25);
    leveled_out[LEG_RL] = vec3_make(-0.20,  0.15, -0.25);
    leveled_out[LEG_RR] = vec3_make(-0.20, -0.15, -0.25);
    for (i = 0; i < ODOM_NUM_LEGS; ++i) {
        anchors_out[i] = vec3_add(body_offset, mat3_mul_vec3(rz, leveled_out[i]));
    }
}

static bool test_yaw_reset_freeze_and_insufficient_active(void)
{
    OdometryConfig cfg = test_make_default_config();
    YawEstimator est;
    Vec3 anchors[ODOM_NUM_LEGS];
    Vec3 leveled[ODOM_NUM_LEGS];
    bool active[ODOM_NUM_LEGS];
    bool updated;
    int i;

    yaw_estimator_reset(&est, &cfg, 1.25);
    TEST_ASSERT_NEAR(est.yaw_rad, 0.0, 1e-15);
    TEST_ASSERT_NEAR(est.yaw_variance, cfg.yaw_variance_floor_rad2, 1e-15);
    TEST_ASSERT_NEAR(est.prev_imu_yaw, 1.25, 1e-15);

    est.yaw_rad = 0.42;
    est.yaw_variance = 3.5e-4;
    yaw_estimator_freeze_tick(&est, -2.10);
    TEST_ASSERT_NEAR(est.yaw_rad, 0.42, 1e-15);
    TEST_ASSERT_NEAR(est.yaw_variance, 3.5e-4, 1e-15);
    TEST_ASSERT_NEAR(est.prev_imu_yaw, -2.10, 1e-15);

    build_rotated_stance_geometry(0.80, vec3_make(0.1, -0.2, 0.25), anchors, leveled);
    for (i = 0; i < ODOM_NUM_LEGS; ++i) {
        active[i] = false;
    }
    updated = yaw_estimator_update(&est, &cfg, anchors, leveled, active, -1.90);
    TEST_ASSERT(!updated);
    TEST_ASSERT_NEAR(est.yaw_rad, 0.42, 1e-15);
    TEST_ASSERT_NEAR(est.yaw_variance, 3.5e-4, 1e-15);
    TEST_ASSERT_NEAR(est.prev_imu_yaw, -2.10, 1e-15);

    active[LEG_FL] = true;
    updated = yaw_estimator_update(&est, &cfg, anchors, leveled, active, -1.90);
    TEST_ASSERT(!updated);
    TEST_ASSERT_NEAR(est.yaw_rad, 0.42, 1e-15);
    TEST_ASSERT_NEAR(est.yaw_variance, 3.5e-4, 1e-15);
    TEST_ASSERT_NEAR(est.prev_imu_yaw, -2.10, 1e-15);
    return true;
}

static bool test_yaw_recovery_against_imu_drift_and_wrap(void)
{
    OdometryConfig cfg = test_make_default_config();
    YawEstimator est;
    Vec3 anchors[ODOM_NUM_LEGS];
    Vec3 leveled[ODOM_NUM_LEGS];
    bool active[ODOM_NUM_LEGS];
    double true_yaw = 0.04;
    double imu_yaw = 1.00;
    double p_pred;
    double r_leg;
    double k_gain;
    double expected_yaw;
    double expected_p;
    bool updated;
    int tick;

    cfg.foot_pos_variance_m2 = 1.0e-5;
    cfg.imu_yaw_process_noise_rad2 = 5.0e-4;
    cfg.yaw_variance_floor_rad2 = 1.0e-6;

    yaw_estimator_reset(&est, &cfg, imu_yaw);

    /* Single-step exact Kalman fusion with 2 diagonal active legs */
    active[LEG_FL] = true;
    active[LEG_FR] = false;
    active[LEG_RL] = false;
    active[LEG_RR] = true;
    build_rotated_stance_geometry(true_yaw, vec3_make(0.5, 0.3, 0.25), anchors, leveled);

    /* IMU reports no delta (stalled/drifting) while true_yaw = 0.04 rad */
    updated = yaw_estimator_update(&est, &cfg, anchors, leveled, active, imu_yaw);
    TEST_ASSERT(updated);

    /* M for 2 diagonal feet at (+-0.2, +-0.15) is 2*(0.04 + 0.0225) = 0.125 */
    p_pred = cfg.yaw_variance_floor_rad2 + cfg.imu_yaw_process_noise_rad2;
    r_leg = (2.0 * cfg.foot_pos_variance_m2) / 0.125;
    k_gain = p_pred / (p_pred + r_leg);
    expected_yaw = k_gain * true_yaw;
    expected_p = (1.0 - k_gain) * p_pred;
    if (expected_p < cfg.yaw_variance_floor_rad2) {
        expected_p = cfg.yaw_variance_floor_rad2;
    }

    TEST_ASSERT_NEAR(est.yaw_rad, expected_yaw, 1e-12);
    TEST_ASSERT_NEAR(est.yaw_variance, expected_p, 1e-12);

    /* Repeated updates converge closely to true_yaw even with IMU stalled */
    for (tick = 0; tick < 30; ++tick) {
        updated = yaw_estimator_update(&est, &cfg, anchors, leveled, active, imu_yaw);
        TEST_ASSERT(updated);
    }
    TEST_ASSERT_NEAR(est.yaw_rad, true_yaw, 1e-6);

    /* Wrapping across +pi/-pi: move est near +pi and cross into negative angle */
    yaw_estimator_reset(&est, &cfg, 3.10);
    est.yaw_rad = 3.10;
    est.yaw_variance = 1.0e-4;
    build_rotated_stance_geometry(-3.08, vec3_make(0.0, 0.0, 0.25), anchors, leveled);
    active[LEG_FR] = true;
    active[LEG_RL] = true;

    /* IMU delta = wrap(-3.08 - 3.10) = +0.103185..., so yaw_pred = -3.08 */
    updated = yaw_estimator_update(&est, &cfg, anchors, leveled, active, -3.08);
    TEST_ASSERT(updated);
    TEST_ASSERT_NEAR(est.yaw_rad, -3.08, 1e-12);
    TEST_ASSERT_NEAR(est.prev_imu_yaw, -3.08, 1e-15);
    return true;
}

static bool test_yaw_three_sigma_outlier_rejection(void)
{
    OdometryConfig cfg = test_make_default_config();
    YawEstimator est;
    Vec3 anchors[ODOM_NUM_LEGS];
    Vec3 leveled[ODOM_NUM_LEGS];
    bool active[ODOM_NUM_LEGS];
    double p_pred;
    double r_leg;
    double innov_std;
    double d_psi_outlier;
    double imu_yaw_0 = 0.50;
    double imu_yaw_1 = 0.52;
    double expected_yaw_pred;
    bool updated;
    int i;

    yaw_estimator_reset(&est, &cfg, imu_yaw_0);
    for (i = 0; i < ODOM_NUM_LEGS; ++i) {
        active[i] = true;
    }

    p_pred = cfg.yaw_variance_floor_rad2 + cfg.imu_yaw_process_noise_rad2;
    r_leg = (2.0 * cfg.foot_pos_variance_m2) / 0.25;
    innov_std = sqrt(p_pred + r_leg);
    expected_yaw_pred = wrap_angle_rad(0.0 + (imu_yaw_1 - imu_yaw_0));

    /* Construct leg measurement > 3 * innov_std away from yaw_pred (simulating severe slip) */
    d_psi_outlier = 5.0 * innov_std;
    build_rotated_stance_geometry(expected_yaw_pred + d_psi_outlier,
                                  vec3_make(0.0, 0.0, 0.25),
                                  anchors, leveled);

    updated = yaw_estimator_update(&est, &cfg, anchors, leveled, active, imu_yaw_1);
    TEST_ASSERT(updated);
    TEST_ASSERT_NEAR(est.yaw_rad, expected_yaw_pred, 1e-12);
    TEST_ASSERT_NEAR(est.yaw_variance, p_pred, 1e-12);
    TEST_ASSERT_NEAR(est.prev_imu_yaw, imu_yaw_1, 1e-15);
    return true;
}

static bool test_yaw_min_stance_spread_skip_and_variance_floor(void)
{
    OdometryConfig cfg = test_make_default_config();
    YawEstimator est;
    Vec3 anchors[ODOM_NUM_LEGS];
    Vec3 leveled[ODOM_NUM_LEGS];
    bool active[ODOM_NUM_LEGS];
    double p_pred;
    bool updated;
    int i;

    /* 1) Degenerate spread M = 0 < min_stance_spread (coincident anchors/feet) */
    cfg.min_stance_spread = 0.05;
    yaw_estimator_reset(&est, &cfg, 0.0);
    for (i = 0; i < ODOM_NUM_LEGS; ++i) {
        anchors[i] = vec3_make(0.1, 0.2, 0.0);
        leveled[i] = vec3_make(0.0, 0.0, -0.25);
        active[i] = (i < 2);
    }

    updated = yaw_estimator_update(&est, &cfg, anchors, leveled, active, 0.12);
    TEST_ASSERT(updated);
    TEST_ASSERT(isfinite(est.yaw_rad));
    TEST_ASSERT(isfinite(est.yaw_variance));
    p_pred = cfg.yaw_variance_floor_rad2 + cfg.imu_yaw_process_noise_rad2;
    TEST_ASSERT_NEAR(est.yaw_rad, 0.12, 1e-12);
    TEST_ASSERT_NEAR(est.yaw_variance, p_pred, 1e-12);

    /* 2) Non-zero M still strictly below min_stance_spread skips leg update */
    anchors[LEG_FL] = vec3_make(0.01, 0.0, 0.0);
    anchors[LEG_FR] = vec3_make(-0.01, 0.0, 0.0);
    leveled[LEG_FL] = vec3_make(0.0, 0.01, -0.25);
    leveled[LEG_FR] = vec3_make(0.0, -0.01, -0.25);
    /* Centered dot/cross magnitude M = 2 * (0.01 * 0.01) = 0.0002 < 0.05 */
    updated = yaw_estimator_update(&est, &cfg, anchors, leveled, active, 0.20);
    TEST_ASSERT(updated);
    TEST_ASSERT_NEAR(est.yaw_rad, 0.20, 1e-12);

    /* 3) Repeated updates never push yaw_variance below yaw_variance_floor_rad2 */
    cfg = test_make_default_config();
    cfg.foot_pos_variance_m2 = 1.0e-10;
    cfg.imu_yaw_process_noise_rad2 = 0.0;
    cfg.yaw_variance_floor_rad2 = 2.5e-5;
    yaw_estimator_reset(&est, &cfg, 0.0);
    build_rotated_stance_geometry(0.0, vec3_make(0.0, 0.0, 0.25), anchors, leveled);
    for (i = 0; i < ODOM_NUM_LEGS; ++i) {
        active[i] = true;
    }
    for (i = 0; i < 200; ++i) {
        updated = yaw_estimator_update(&est, &cfg, anchors, leveled, active, 0.0);
        TEST_ASSERT(updated);
        TEST_ASSERT(est.yaw_variance >= cfg.yaw_variance_floor_rad2 - 1e-18);
    }
    TEST_ASSERT_NEAR(est.yaw_variance, cfg.yaw_variance_floor_rad2, 1e-15);
    return true;
}

int run_yaw_estimator_tests(void)
{
    int failed_start = g_tests_failed;
    RUN_TEST(test_yaw_reset_freeze_and_insufficient_active);
    RUN_TEST(test_yaw_recovery_against_imu_drift_and_wrap);
    RUN_TEST(test_yaw_three_sigma_outlier_rejection);
    RUN_TEST(test_yaw_min_stance_spread_skip_and_variance_floor);
    return g_tests_failed - failed_start;
}
