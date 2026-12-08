#ifndef ODOM_TEST_COMMON_H
#define ODOM_TEST_COMMON_H

#include "odometry_types.h"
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

typedef bool (*OdomTestFn)(void);

void test_run_case(const char* name, OdomTestFn fn);
bool test_assert_impl(bool cond, const char* expr, const char* file, int line);
bool test_assert_near_impl(double actual, double expected, double tol,
                           const char* actual_expr, const char* expected_expr,
                           const char* file, int line);

OdometryConfig test_make_default_config(void);
OdometryInput test_make_nominal_input(double timestamp_s);
double test_make_nan(void);
double test_make_inf(void);
bool test_pose_equal_exact(const PoseSnapshot* a, const PoseSnapshot* b);

int run_math_transforms_tests(void);
int run_anchor_manager_tests(void);
int run_yaw_estimator_tests(void);
int run_position_estimator_tests(void);
int run_odometry_coordinator_tests(void);

#define TEST_ASSERT(cond) \
    if (!test_assert_impl((cond), #cond, __FILE__, __LINE__)) { \
        return false; \
    }

#define TEST_ASSERT_NEAR(actual, expected, tol) \
    if (!test_assert_near_impl((actual), (expected), (tol), #actual, #expected, __FILE__, __LINE__)) { \
        return false; \
    }

#define TEST_ASSERT_VEC3_NEAR(actual, expected, tol) \
    if (!test_assert_near_impl((actual).x, (expected).x, (tol), #actual ".x", #expected ".x", __FILE__, __LINE__) || \
        !test_assert_near_impl((actual).y, (expected).y, (tol), #actual ".y", #expected ".y", __FILE__, __LINE__) || \
        !test_assert_near_impl((actual).z, (expected).z, (tol), #actual ".z", #expected ".z", __FILE__, __LINE__)) { \
        return false; \
    }

#define RUN_TEST(fn) test_run_case(#fn, (fn))

#ifdef __cplusplus
}
#endif

#endif /* ODOM_TEST_COMMON_H */
