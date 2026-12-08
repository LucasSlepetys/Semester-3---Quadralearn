#include "test_common.h"

static double mat3_det(Mat3 m)
{
    return m.m[0][0] * (m.m[1][1] * m.m[2][2] - m.m[1][2] * m.m[2][1]) -
           m.m[0][1] * (m.m[1][0] * m.m[2][2] - m.m[1][2] * m.m[2][0]) +
           m.m[0][2] * (m.m[1][0] * m.m[2][1] - m.m[1][1] * m.m[2][0]);
}

static Mat3 mat3_transpose(Mat3 m)
{
    Mat3 t;
    int r;
    int c;
    for (r = 0; r < 3; ++r) {
        for (c = 0; c < 3; ++c) {
            t.m[r][c] = m.m[c][r];
        }
    }
    return t;
}

static bool test_vec3_operations(void)
{
    Vec3 a = vec3_make(1.0, -2.0, 3.5);
    Vec3 b = vec3_make(-0.5, 4.0, -1.5);
    Vec3 sum = vec3_add(a, b);
    Vec3 diff = vec3_sub(a, b);
    Vec3 scaled = vec3_scale(a, 2.5);
    Vec3 zero = vec3_make(0.0, 0.0, 0.0);

    TEST_ASSERT_VEC3_NEAR(sum, vec3_make(0.5, 2.0, 2.0), 1e-12);
    TEST_ASSERT_VEC3_NEAR(diff, vec3_make(1.5, -6.0, 5.0), 1e-12);
    TEST_ASSERT_VEC3_NEAR(scaled, vec3_make(2.5, -5.0, 8.75), 1e-12);
    TEST_ASSERT_NEAR(vec3_norm(vec3_make(3.0, 4.0, 12.0)), 13.0, 1e-12);
    TEST_ASSERT_NEAR(vec3_norm(zero), 0.0, 1e-15);
    return true;
}

static bool test_wrap_angle_in_range_and_boundaries(void)
{
    double tiny = 1.23456789012345e-14;

    TEST_ASSERT(wrap_angle_rad(0.0) == 0.0);
    TEST_ASSERT(wrap_angle_rad(tiny) == tiny);
    TEST_ASSERT(wrap_angle_rad(-tiny) == -tiny);
    TEST_ASSERT(wrap_angle_rad(ODOM_PI) == ODOM_PI);
    TEST_ASSERT(wrap_angle_rad(-ODOM_PI) == -ODOM_PI);
    TEST_ASSERT_NEAR(wrap_angle_rad(0.75), 0.75, 1e-15);
    TEST_ASSERT_NEAR(wrap_angle_rad(-2.25), -2.25, 1e-15);
    return true;
}

static bool test_wrap_angle_across_pi_and_multiturn(void)
{
    double w1 = wrap_angle_rad(ODOM_PI + 0.1);
    double w2 = wrap_angle_rad(-ODOM_PI - 0.1);
    double w3 = wrap_angle_rad(5.0 * ODOM_PI + 0.2);
    double w4 = wrap_angle_rad(-7.0 * ODOM_PI - 0.3);
    double w_nan = wrap_angle_rad(test_make_nan());
    double w_inf = wrap_angle_rad(test_make_inf());

    TEST_ASSERT_NEAR(w1, -ODOM_PI + 0.1, 1e-12);
    TEST_ASSERT_NEAR(w2,  ODOM_PI - 0.1, 1e-12);
    TEST_ASSERT_NEAR(w3, -ODOM_PI + 0.2, 1e-12);
    TEST_ASSERT_NEAR(w4,  ODOM_PI - 0.3, 1e-12);
    TEST_ASSERT(w1 >= -ODOM_PI && w1 <= ODOM_PI);
    TEST_ASSERT(w2 >= -ODOM_PI && w2 <= ODOM_PI);
    TEST_ASSERT(w3 >= -ODOM_PI && w3 <= ODOM_PI);
    TEST_ASSERT(w4 >= -ODOM_PI && w4 <= ODOM_PI);
    TEST_ASSERT(!isfinite(w_nan));
    TEST_ASSERT(!isfinite(w_inf));
    return true;
}

static bool check_so3_matrix(Mat3 r)
{
    Mat3 rt = mat3_transpose(r);
    Mat3 prod1 = mat3_mul(rt, r);
    Mat3 prod2 = mat3_mul(r, rt);
    int i;
    int j;

    TEST_ASSERT_NEAR(mat3_det(r), 1.0, 1e-12);
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            double expected = (i == j) ? 1.0 : 0.0;
            TEST_ASSERT_NEAR(prod1.m[i][j], expected, 1e-12);
            TEST_ASSERT_NEAR(prod2.m[i][j], expected, 1e-12);
        }
    }
    return true;
}

static bool test_rotation_orthogonality_and_composition(void)
{
    static const double rolls[5]  = {0.0, 0.15, -0.70, 1.5707963267948966, 0.42};
    static const double pitches[5] = {0.0, -0.10, 0.85, 0.30, -0.61};
    static const double yaws[5]   = {0.0, 1.20, -2.50, -0.7853981633974483, ODOM_PI};
    int k;
    int i;
    int j;

    for (k = 0; k < 5; ++k) {
        Mat3 r_tilt = mat3_r_tilt(rolls[k], pitches[k]);
        Mat3 r_orb = mat3_o_r_b(rolls[k], pitches[k], yaws[k]);
        Mat3 expected_tilt = mat3_mul(mat3_r_y(pitches[k]), mat3_r_x(rolls[k]));
        Mat3 expected_orb = mat3_mul(mat3_r_z(yaws[k]), r_tilt);

        if (!check_so3_matrix(r_tilt)) {
            return false;
        }
        if (!check_so3_matrix(r_orb)) {
            return false;
        }
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                TEST_ASSERT_NEAR(r_tilt.m[i][j], expected_tilt.m[i][j], 1e-12);
                TEST_ASSERT_NEAR(r_orb.m[i][j], expected_orb.m[i][j], 1e-12);
            }
        }
    }
    return true;
}

static bool test_level_foot_vector(void)
{
    Vec3 f_id = level_foot_vector(0.0, 0.0, vec3_make(0.2, -0.15, -0.25));
    Vec3 f_roll90_y = level_foot_vector(0.5 * ODOM_PI, 0.0, vec3_make(0.0, 1.0, 0.0));
    Vec3 f_roll90_z = level_foot_vector(0.5 * ODOM_PI, 0.0, vec3_make(0.0, 0.0, -1.0));
    Vec3 f_pitch90_x = level_foot_vector(0.0, 0.5 * ODOM_PI, vec3_make(1.0, 0.0, 0.0));
    Vec3 f_pitch90_z = level_foot_vector(0.0, 0.5 * ODOM_PI, vec3_make(0.0, 0.0, -1.0));

    double phi = 0.31;
    double theta = -0.22;
    Vec3 true_leveled = vec3_make(0.20, 0.15, -0.28);
    Mat3 r_tilt = mat3_r_tilt(phi, theta);
    Mat3 r_tilt_t = mat3_transpose(r_tilt);
    Vec3 foot_body = mat3_mul_vec3(r_tilt_t, true_leveled);
    Vec3 recovered = level_foot_vector(phi, theta, foot_body);

    TEST_ASSERT_VEC3_NEAR(f_id, vec3_make(0.2, -0.15, -0.25), 1e-12);
    TEST_ASSERT_VEC3_NEAR(f_roll90_y, vec3_make(0.0, 0.0, 1.0), 1e-12);
    TEST_ASSERT_VEC3_NEAR(f_roll90_z, vec3_make(0.0, 1.0, 0.0), 1e-12);
    TEST_ASSERT_VEC3_NEAR(f_pitch90_x, vec3_make(0.0, 0.0, -1.0), 1e-12);
    TEST_ASSERT_VEC3_NEAR(f_pitch90_z, vec3_make(-1.0, 0.0, 0.0), 1e-12);
    TEST_ASSERT_VEC3_NEAR(recovered, true_leveled, 1e-12);
    TEST_ASSERT_NEAR(vec3_norm(recovered), vec3_norm(foot_body), 1e-12);
    return true;
}

int run_math_transforms_tests(void)
{
    int failed_start = g_tests_failed;
    RUN_TEST(test_vec3_operations);
    RUN_TEST(test_wrap_angle_in_range_and_boundaries);
    RUN_TEST(test_wrap_angle_across_pi_and_multiturn);
    RUN_TEST(test_rotation_orthogonality_and_composition);
    RUN_TEST(test_level_foot_vector);
    return g_tests_failed - failed_start;
}
