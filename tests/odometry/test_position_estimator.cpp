#include "test_common.h"
#include "position_estimator/position_estimator.h"

static void build_consistent_positions(Vec3 true_body_pos,
                                       double yaw_rad,
                                       Vec3 anchors_out[ODOM_NUM_LEGS],
                                       Vec3 leveled_out[ODOM_NUM_LEGS])
{
    Mat3 rz = mat3_r_z(yaw_rad);
    int i;
    leveled_out[LEG_FL] = vec3_make( 0.20,  0.15, -0.25);
    leveled_out[LEG_FR] = vec3_make( 0.20, -0.15, -0.25);
    leveled_out[LEG_RL] = vec3_make(-0.20,  0.15, -0.25);
    leveled_out[LEG_RR] = vec3_make(-0.20, -0.15, -0.25);
    for (i = 0; i < ODOM_NUM_LEGS; ++i) {
        anchors_out[i] = vec3_add(true_body_pos, mat3_mul_vec3(rz, leveled_out[i]));
    }
}

static bool test_pos_guards_and_insufficient_legs(void)
{
    OdometryConfig cfg = test_make_default_config();
    Vec3 anchors[ODOM_NUM_LEGS];
    Vec3 leveled[ODOM_NUM_LEGS];
    bool active[ODOM_NUM_LEGS];
    Vec3 prev_pos = vec3_make(1.2, -0.4, 0.25);
    Vec3 out_pos = vec3_make(9.9, 9.9, 9.9);
    int i;

    build_consistent_positions(vec3_make(1.3, -0.3, 0.26), 0.2, anchors, leveled);
    for (i = 0; i < ODOM_NUM_LEGS; ++i) {
        active[i] = true;
    }

    TEST_ASSERT(!position_estimator_update(NULL, anchors, leveled, active, 0.2, prev_pos, &out_pos));
    TEST_ASSERT(!position_estimator_update(&cfg, anchors, leveled, active, 0.2, prev_pos, NULL));

    for (i = 0; i < ODOM_NUM_LEGS; ++i) {
        active[i] = false;
    }
    TEST_ASSERT(!position_estimator_update(&cfg, anchors, leveled, active, 0.2, prev_pos, &out_pos));
    TEST_ASSERT_VEC3_NEAR(out_pos, prev_pos, 1e-15);

    active[LEG_FL] = true;
    out_pos = vec3_make(9.9, 9.9, 9.9);
    TEST_ASSERT(!position_estimator_update(&cfg, anchors, leveled, active, 0.2, prev_pos, &out_pos));
    TEST_ASSERT_VEC3_NEAR(out_pos, prev_pos, 1e-15);
    return true;
}

static bool test_pos_equal_weighting_when_feet_agree(void)
{
    OdometryConfig cfg = test_make_default_config();
    Vec3 anchors[ODOM_NUM_LEGS];
    Vec3 leveled[ODOM_NUM_LEGS];
    bool active[ODOM_NUM_LEGS];
    Vec3 base_pos = vec3_make(0.8, -0.3, 0.25);
    Vec3 out_pos;
    double yaw = 0.65;
    int i;

    cfg.slip_residual_threshold_m = 0.05;
    build_consistent_positions(base_pos, yaw, anchors, leveled);
    /* Add small perturbations (< threshold) whose mean is (+0.002, -0.001, +0.0005) */
    anchors[LEG_FL] = vec3_add(anchors[LEG_FL], vec3_make( 0.006, -0.002,  0.002));
    anchors[LEG_FR] = vec3_add(anchors[LEG_FR], vec3_make(-0.002,  0.004, -0.001));
    anchors[LEG_RL] = vec3_add(anchors[LEG_RL], vec3_make( 0.004, -0.004,  0.001));
    anchors[LEG_RR] = vec3_add(anchors[LEG_RR], vec3_make( 0.000, -0.002,  0.000));

    for (i = 0; i < ODOM_NUM_LEGS; ++i) {
        active[i] = true;
    }
    TEST_ASSERT(position_estimator_update(&cfg, anchors, leveled, active, yaw, base_pos, &out_pos));
    TEST_ASSERT_VEC3_NEAR(out_pos, vec3_add(base_pos, vec3_make(0.002, -0.001, 0.0005)), 1e-12);
    return true;
}

static bool test_pos_n4_and_n3_single_foot_slip_median_isolation(void)
{
    OdometryConfig cfg = test_make_default_config();
    Vec3 anchors[ODOM_NUM_LEGS];
    Vec3 leveled[ODOM_NUM_LEGS];
    bool active[ODOM_NUM_LEGS];
    Vec3 true_pos = vec3_make(1.0, -0.5, 0.25);
    Vec3 out_pos;
    double yaw = -0.45;
    double w_good;
    double w_slip;
    double expected_x;
    int i;

    cfg.foot_pos_variance_m2 = 1.0e-4;
    cfg.slip_residual_threshold_m = 0.03;
    cfg.slip_variance_inflation = 1.0e4;

    /* N = 4: LEG_RR slips by +0.20 m in X */
    build_consistent_positions(true_pos, yaw, anchors, leveled);
    anchors[LEG_RR].x += 0.20;
    for (i = 0; i < ODOM_NUM_LEGS; ++i) {
        active[i] = true;
    }

    TEST_ASSERT(position_estimator_update(&cfg, anchors, leveled, active, yaw,
                                          vec3_make(0.0, 0.0, 0.0), &out_pos));
    w_good = 1.0 / cfg.foot_pos_variance_m2;
    w_slip = 1.0 / (cfg.foot_pos_variance_m2 * cfg.slip_variance_inflation);
    expected_x = (3.0 * w_good * true_pos.x + w_slip * (true_pos.x + 0.20)) /
                 (3.0 * w_good + w_slip);
    TEST_ASSERT_NEAR(out_pos.x, expected_x, 1e-12);
    TEST_ASSERT_NEAR(out_pos.x, true_pos.x, 1e-4);
    TEST_ASSERT_NEAR(out_pos.y, true_pos.y, 1e-12);
    TEST_ASSERT_NEAR(out_pos.z, true_pos.z, 1e-12);

    /* N = 3: LEG_FR is SWING, LEG_RL slips by -0.25 m in Y */
    build_consistent_positions(true_pos, yaw, anchors, leveled);
    active[LEG_FR] = false;
    anchors[LEG_RL].y -= 0.25;
    TEST_ASSERT(position_estimator_update(&cfg, anchors, leveled, active, yaw,
                                          vec3_make(0.0, 0.0, 0.0), &out_pos));
    TEST_ASSERT_NEAR(out_pos.x, true_pos.x, 1e-12);
    TEST_ASSERT_NEAR(out_pos.y, true_pos.y, 1e-4);
    TEST_ASSERT_NEAR(out_pos.z, true_pos.z, 1e-12);
    return true;
}

static bool test_pos_n2_single_foot_slip_and_per_tick_reset(void)
{
    OdometryConfig cfg = test_make_default_config();
    Vec3 anchors[ODOM_NUM_LEGS];
    Vec3 leveled[ODOM_NUM_LEGS];
    bool active[ODOM_NUM_LEGS];
    Vec3 true_pos = vec3_make(0.40, 0.20, 0.25);
    Vec3 prev_pos = vec3_make(0.395, 0.200, 0.250);
    Vec3 out_pos;
    double yaw = 0.30;
    double w_good;
    double w_slip;
    double expected_x;

    cfg.foot_pos_variance_m2 = 1.0e-4;
    cfg.slip_residual_threshold_m = 0.03;
    cfg.slip_variance_inflation = 1.0e4;

    /* N = 2: FL + RR active; RR slips by +0.20 m in X */
    build_consistent_positions(true_pos, yaw, anchors, leveled);
    active[LEG_FL] = true;
    active[LEG_FR] = false;
    active[LEG_RL] = false;
    active[LEG_RR] = true;
    anchors[LEG_RR].x += 0.20;

    TEST_ASSERT(position_estimator_update(&cfg, anchors, leveled, active, yaw, prev_pos, &out_pos));
    w_good = 1.0 / cfg.foot_pos_variance_m2;
    w_slip = 1.0 / (cfg.foot_pos_variance_m2 * cfg.slip_variance_inflation);
    expected_x = (w_good * true_pos.x + w_slip * (true_pos.x + 0.20)) / (w_good + w_slip);
    TEST_ASSERT_NEAR(out_pos.x, expected_x, 1e-12);
    TEST_ASSERT_NEAR(out_pos.x, true_pos.x, 1e-4);

    /* Next tick: RR recovers and agrees within threshold -> equal 50/50 weights restored immediately */
    build_consistent_positions(true_pos, yaw, anchors, leveled);
    anchors[LEG_RR].x += 0.02; /* 0.02 m <= 0.03 m threshold */
    TEST_ASSERT(position_estimator_update(&cfg, anchors, leveled, active, yaw, true_pos, &out_pos));
    TEST_ASSERT_NEAR(out_pos.x, true_pos.x + 0.01, 1e-12);
    TEST_ASSERT_NEAR(out_pos.y, true_pos.y, 1e-12);
    TEST_ASSERT_NEAR(out_pos.z, true_pos.z, 1e-12);
    return true;
}

int run_position_estimator_tests(void)
{
    int failed_start = g_tests_failed;
    RUN_TEST(test_pos_guards_and_insufficient_legs);
    RUN_TEST(test_pos_equal_weighting_when_feet_agree);
    RUN_TEST(test_pos_n4_and_n3_single_foot_slip_median_isolation);
    RUN_TEST(test_pos_n2_single_foot_slip_and_per_tick_reset);
    return g_tests_failed - failed_start;
}
