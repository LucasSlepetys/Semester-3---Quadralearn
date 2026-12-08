#include "test_common.h"
#include "odometry.h"

static Mat3 coord_mat3_transpose(Mat3 m)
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

static OdometryInput make_input_from_world(Vec3 body_pos,
                                           double roll,
                                           double pitch,
                                           double yaw_true,
                                           double imu_yaw,
                                           const Vec3 world_feet[ODOM_NUM_LEGS],
                                           const LegContactState states[ODOM_NUM_LEGS],
                                           const uint32_t counts[ODOM_NUM_LEGS],
                                           double timestamp_s)
{
    OdometryInput in;
    Mat3 o_r_b_t = coord_mat3_transpose(mat3_o_r_b(roll, pitch, yaw_true));
    int i;

    in.imu.roll_rad = roll;
    in.imu.pitch_rad = pitch;
    in.imu.yaw_rad = imu_yaw;
    for (i = 0; i < ODOM_NUM_LEGS; ++i) {
        in.foot_pos_body[i] = mat3_mul_vec3(o_r_b_t, vec3_sub(world_feet[i], body_pos));
        in.leg_state[i] = states[i];
        in.transition_count[i] = counts[i];
    }
    in.timestamp_s = timestamp_s;
    return in;
}

/* MUST run first before any successful init_odometry() call */
static bool test_coordinator_not_initialized_guards(void)
{
    OdometryConfig valid_cfg = test_make_default_config();
    OdometryConfig invalid_cfg = test_make_default_config();
    OdometryInput valid_in = test_make_nominal_input(1.0);
    PoseSnapshot zero_pose;
    PoseSnapshot snap;

    memset(&zero_pose, 0, sizeof(zero_pose));
    snap = get_pose_snapshot();
    TEST_ASSERT(test_pose_equal_exact(&snap, &zero_pose));

    TEST_ASSERT(reset_odometry(valid_in) == NOT_INITIALIZED);
    snap = get_pose_snapshot();
    TEST_ASSERT(test_pose_equal_exact(&snap, &zero_pose));

    TEST_ASSERT(update_odometry(valid_in) == NOT_INITIALIZED);
    snap = get_pose_snapshot();
    TEST_ASSERT(test_pose_equal_exact(&snap, &zero_pose));

    invalid_cfg.foot_pos_variance_m2 = 0.0;
    TEST_ASSERT(init_odometry(invalid_cfg) == INVALID_INPUT);
    TEST_ASSERT(reset_odometry(valid_in) == NOT_INITIALIZED);

    /* Now initialize cleanly, but do NOT reset yet */
    TEST_ASSERT(init_odometry(valid_cfg) == OK);
    snap = get_pose_snapshot();
    TEST_ASSERT(test_pose_equal_exact(&snap, &zero_pose));

    TEST_ASSERT(update_odometry(valid_in) == NOT_INITIALIZED);
    snap = get_pose_snapshot();
    TEST_ASSERT(test_pose_equal_exact(&snap, &zero_pose));
    return true;
}

static bool test_coordinator_invalid_config_and_inputs_preserve_state(void)
{
    OdometryConfig cfg = test_make_default_config();
    Vec3 world_feet[ODOM_NUM_LEGS];
    LegContactState states[ODOM_NUM_LEGS];
    uint32_t counts[ODOM_NUM_LEGS];
    OdometryInput in0;
    OdometryInput in1;
    OdometryInput in2;
    PoseSnapshot saved_pose;
    PoseSnapshot snap;
    double bad_nan = test_make_nan();
    double bad_inf = test_make_inf();
    int i;

    world_feet[LEG_FL] = vec3_make( 0.20,  0.15, 0.0);
    world_feet[LEG_FR] = vec3_make( 0.20, -0.15, 0.0);
    world_feet[LEG_RL] = vec3_make(-0.20,  0.15, 0.0);
    world_feet[LEG_RR] = vec3_make(-0.20, -0.15, 0.0);
    for (i = 0; i < ODOM_NUM_LEGS; ++i) {
        states[i] = STANCE;
        counts[i] = 1U;
    }

    TEST_ASSERT(init_odometry(cfg) == OK);
    in0 = make_input_from_world(vec3_make(0.0, 0.0, 0.25), 0.0, 0.0, 0.0, 0.40,
                                world_feet, states, counts, 1.0);
    TEST_ASSERT(reset_odometry(in0) == OK);

    in1 = make_input_from_world(vec3_make(0.06, -0.02, 0.26), 0.03, -0.02, 0.05, 0.45,
                                world_feet, states, counts, 1.02);
    TEST_ASSERT(update_odometry(in1) == OK);
    saved_pose = get_pose_snapshot();
    TEST_ASSERT_NEAR(saved_pose.x, 0.06, 1e-12);
    TEST_ASSERT_NEAR(saved_pose.y, -0.02, 1e-12);
    TEST_ASSERT_NEAR(saved_pose.z, 0.26, 1e-12);
    TEST_ASSERT_NEAR(saved_pose.yaw, 0.05, 1e-12);

    /* Invalid init_odometry configs must leave all state untouched */
    {
        OdometryConfig bad_cfgs[14];
        int k;
        for (k = 0; k < 14; ++k) {
            bad_cfgs[k] = cfg;
        }
        bad_cfgs[0].foot_pos_variance_m2 = 0.0;
        bad_cfgs[1].foot_pos_variance_m2 = -1e-4;
        bad_cfgs[2].foot_pos_variance_m2 = bad_nan;
        bad_cfgs[3].imu_yaw_process_noise_rad2 = -1e-6;
        bad_cfgs[4].imu_yaw_process_noise_rad2 = bad_inf;
        bad_cfgs[5].yaw_variance_floor_rad2 = 0.0;
        bad_cfgs[6].yaw_variance_floor_rad2 = -1e-5;
        bad_cfgs[7].min_stance_spread = 0.0;
        bad_cfgs[8].min_stance_spread = -0.1;
        bad_cfgs[9].slip_residual_threshold_m = 0.0;
        bad_cfgs[10].slip_residual_threshold_m = bad_nan;
        bad_cfgs[11].slip_variance_inflation = 0.99;
        bad_cfgs[12].slip_variance_inflation = -5.0;
        bad_cfgs[13].slip_variance_inflation = bad_inf;

        for (k = 0; k < 14; ++k) {
            TEST_ASSERT(init_odometry(bad_cfgs[k]) == INVALID_INPUT);
            snap = get_pose_snapshot();
            TEST_ASSERT(test_pose_equal_exact(&snap, &saved_pose));
        }
    }

    /* Special check: imu_yaw_process_noise_rad2 == 0.0 is valid (tested later, not invalid here) */

    /* Invalid reset_odometry and update_odometry inputs must leave all state untouched */
    {
        OdometryInput bad_in;

        bad_in = in1;
        bad_in.imu.roll_rad = bad_nan;
        TEST_ASSERT(reset_odometry(bad_in) == INVALID_INPUT);
        TEST_ASSERT(update_odometry(bad_in) == INVALID_INPUT);
        snap = get_pose_snapshot();
        TEST_ASSERT(test_pose_equal_exact(&snap, &saved_pose));

        bad_in = in1;
        bad_in.imu.pitch_rad = bad_inf;
        TEST_ASSERT(update_odometry(bad_in) == INVALID_INPUT);

        bad_in = in1;
        bad_in.imu.yaw_rad = -bad_inf;
        TEST_ASSERT(update_odometry(bad_in) == INVALID_INPUT);

        bad_in = in1;
        bad_in.timestamp_s = bad_nan;
        TEST_ASSERT(reset_odometry(bad_in) == INVALID_INPUT);
        TEST_ASSERT(update_odometry(bad_in) == INVALID_INPUT);

        bad_in = in1;
        bad_in.foot_pos_body[LEG_RL].y = bad_nan;
        TEST_ASSERT(update_odometry(bad_in) == INVALID_INPUT);

        bad_in = in1;
        bad_in.foot_pos_body[LEG_FR].z = bad_inf;
        TEST_ASSERT(reset_odometry(bad_in) == INVALID_INPUT);

        bad_in = in1;
        bad_in.leg_state[LEG_RR] = (LegContactState)99;
        TEST_ASSERT(reset_odometry(bad_in) == INVALID_INPUT);
        TEST_ASSERT(update_odometry(bad_in) == INVALID_INPUT);

        snap = get_pose_snapshot();
        TEST_ASSERT(test_pose_equal_exact(&snap, &saved_pose));
    }

    /* Subsequent valid update continues cleanly without any state corruption */
    in2 = make_input_from_world(vec3_make(0.11, -0.01, 0.25), 0.0, 0.0, 0.08, 0.48,
                                world_feet, states, counts, 1.04);
    TEST_ASSERT(update_odometry(in2) == OK);
    snap = get_pose_snapshot();
    TEST_ASSERT_NEAR(snap.x, 0.11, 1e-12);
    TEST_ASSERT_NEAR(snap.y, -0.01, 1e-12);
    TEST_ASSERT_NEAR(snap.z, 0.25, 1e-12);
    TEST_ASSERT_NEAR(snap.yaw, 0.08, 1e-12);
    TEST_ASSERT_NEAR(snap.timestamp_s, 1.04, 1e-15);
    return true;
}

static bool test_coordinator_zero_pose_jump_after_nonzero_reset(void)
{
    OdometryConfig cfg = test_make_default_config();
    OdometryInput in;
    PoseSnapshot snap0;
    PoseSnapshot snap1;
    double expected_z0 = 0.0;
    int i;

    cfg.imu_yaw_process_noise_rad2 = 0.0; /* Verify 0.0 process noise is accepted */
    TEST_ASSERT(init_odometry(cfg) == OK);

    in = test_make_nominal_input(10.0);
    in.imu.roll_rad = 0.15;
    in.imu.pitch_rad = -0.10;
    in.imu.yaw_rad = 1.20;
    in.transition_count[LEG_FL] = 5U;
    in.transition_count[LEG_FR] = 12U;
    in.transition_count[LEG_RL] = 3U;
    in.transition_count[LEG_RR] = 8U;

    for (i = 0; i < ODOM_NUM_LEGS; ++i) {
        Vec3 lf = level_foot_vector(in.imu.roll_rad, in.imu.pitch_rad, in.foot_pos_body[i]);
        expected_z0 += -lf.z;
    }
    expected_z0 *= 0.25;

    TEST_ASSERT(reset_odometry(in) == OK);
    snap0 = get_pose_snapshot();
    TEST_ASSERT_NEAR(snap0.x, 0.0, 1e-15);
    TEST_ASSERT_NEAR(snap0.y, 0.0, 1e-15);
    TEST_ASSERT_NEAR(snap0.z, expected_z0, 1e-12);
    TEST_ASSERT_NEAR(snap0.roll, 0.15, 1e-15);
    TEST_ASSERT_NEAR(snap0.pitch, -0.10, 1e-15);
    TEST_ASSERT_NEAR(snap0.yaw, 0.0, 1e-15);
    TEST_ASSERT_NEAR(snap0.timestamp_s, 10.0, 1e-15);

    /* Tick 1 with unchanged robot pose & transition counts -> zero pose jump */
    in.timestamp_s = 10.01;
    TEST_ASSERT(update_odometry(in) == OK);
    snap1 = get_pose_snapshot();
    TEST_ASSERT_NEAR(snap1.x, 0.0, 1e-12);
    TEST_ASSERT_NEAR(snap1.y, 0.0, 1e-12);
    TEST_ASSERT_NEAR(snap1.z, expected_z0, 1e-12);
    TEST_ASSERT_NEAR(snap1.roll, 0.15, 1e-15);
    TEST_ASSERT_NEAR(snap1.pitch, -0.10, 1e-15);
    TEST_ASSERT_NEAR(snap1.yaw, 0.0, 1e-12);
    TEST_ASSERT_NEAR(snap1.timestamp_s, 10.01, 1e-15);
    return true;
}

static bool test_coordinator_insufficient_stance_legs_freeze_and_recovery(void)
{
    OdometryConfig cfg = test_make_default_config();
    Vec3 world_feet[ODOM_NUM_LEGS];
    LegContactState states[ODOM_NUM_LEGS];
    uint32_t counts[ODOM_NUM_LEGS];
    OdometryInput in;
    PoseSnapshot frozen_pose;
    PoseSnapshot snap;
    Vec3 p1 = vec3_make(0.05, 0.02, 0.25);
    double yaw1 = 0.04;
    Vec3 p4 = vec3_make(0.08, 0.03, 0.25);
    double yaw4 = 0.06;
    int i;

    world_feet[LEG_FL] = vec3_make( 0.20,  0.15, 0.0);
    world_feet[LEG_FR] = vec3_make( 0.20, -0.15, 0.0);
    world_feet[LEG_RL] = vec3_make(-0.20,  0.15, 0.0);
    world_feet[LEG_RR] = vec3_make(-0.20, -0.15, 0.0);
    for (i = 0; i < ODOM_NUM_LEGS; ++i) {
        states[i] = STANCE;
        counts[i] = 0U;
    }

    TEST_ASSERT(init_odometry(cfg) == OK);
    in = make_input_from_world(vec3_make(0.0, 0.0, 0.25), 0.0, 0.0, 0.0, 0.50,
                               world_feet, states, counts, 0.0);
    TEST_ASSERT(reset_odometry(in) == OK);

    /* Tick 1: valid move with all 4 legs */
    in = make_input_from_world(p1, 0.0, 0.0, yaw1, 0.54,
                               world_feet, states, counts, 0.02);
    TEST_ASSERT(update_odometry(in) == OK);
    frozen_pose = get_pose_snapshot();
    TEST_ASSERT_NEAR(frozen_pose.x, p1.x, 1e-12);
    TEST_ASSERT_NEAR(frozen_pose.y, p1.y, 1e-12);
    TEST_ASSERT_NEAR(frozen_pose.yaw, yaw1, 1e-12);

    /* Tick 2: FR and RL lift (SWING), RR has missed lift-and-land (STANCE with count jump),
       leaving only FL active (N = 1 < 2). Pose must freeze while RR is anchored at new spot
       using frozen pose + current IMU tilt (roll=0.06, pitch=-0.04), and prev_imu_yaw updates. */
    states[LEG_FR] = SWING;
    counts[LEG_FR] = 1U;
    states[LEG_RL] = SWING;
    counts[LEG_RL] = 1U;
    states[LEG_RR] = STANCE;
    counts[LEG_RR] = 2U;
    world_feet[LEG_RR] = vec3_make(-0.15, -0.14, 0.0);

    in = make_input_from_world(p1, 0.06, -0.04, yaw1, 0.62,
                               world_feet, states, counts, 0.04);
    TEST_ASSERT(update_odometry(in) == INSUFFICIENT_STANCE_LEGS);
    snap = get_pose_snapshot();
    TEST_ASSERT(test_pose_equal_exact(&snap, &frozen_pose));

    /* Tick 3: FL lifts (SWING), FR lands (STANCE, count=2) -> only RR was anchored before Tick 3,
       so active_count == 1 < 2 again; pose stays frozen while FR is anchored at new spot. */
    states[LEG_FL] = SWING;
    counts[LEG_FL] = 1U;
    states[LEG_FR] = STANCE;
    counts[LEG_FR] = 2U;
    world_feet[LEG_FR] = vec3_make(0.26, -0.14, 0.0);

    in = make_input_from_world(p1, -0.02, 0.03, yaw1, 0.63,
                               world_feet, states, counts, 0.06);
    TEST_ASSERT(update_odometry(in) == INSUFFICIENT_STANCE_LEGS);
    snap = get_pose_snapshot();
    TEST_ASSERT(test_pose_equal_exact(&snap, &frozen_pose));

    /* Tick 4: RR and FR now both have valid anchors (N = 2 >= 2) -> automatic recovery to OK */
    in = make_input_from_world(p4, 0.0, 0.0, yaw4, 0.65,
                               world_feet, states, counts, 0.08);
    TEST_ASSERT(update_odometry(in) == OK);
    snap = get_pose_snapshot();
    TEST_ASSERT_NEAR(snap.x, p4.x, 1e-12);
    TEST_ASSERT_NEAR(snap.y, p4.y, 1e-12);
    TEST_ASSERT_NEAR(snap.z, p4.z, 1e-12);
    TEST_ASSERT_NEAR(snap.yaw, yaw4, 1e-12);
    TEST_ASSERT_NEAR(snap.timestamp_s, 0.08, 1e-15);
    return true;
}

static bool test_coordinator_trot_gait_crossing_pi_and_slip(void)
{
    OdometryConfig cfg = test_make_default_config();
    Vec3 nominal_body_feet[ODOM_NUM_LEGS];
    Vec3 world_feet[ODOM_NUM_LEGS];
    LegContactState states[ODOM_NUM_LEGS];
    uint32_t counts[ODOM_NUM_LEGS];
    Vec3 p_true = vec3_make(0.0, 0.0, 0.25);
    double yaw_true = 0.0;
    double imu_offset = 0.75;
    OdometryInput in;
    PoseSnapshot snap;
    int tick;
    int i;

    nominal_body_feet[LEG_FL] = vec3_make( 0.20,  0.15, -0.25);
    nominal_body_feet[LEG_FR] = vec3_make( 0.20, -0.15, -0.25);
    nominal_body_feet[LEG_RL] = vec3_make(-0.20,  0.15, -0.25);
    nominal_body_feet[LEG_RR] = vec3_make(-0.20, -0.15, -0.25);

    for (i = 0; i < ODOM_NUM_LEGS; ++i) {
        world_feet[i] = vec3_add(p_true, nominal_body_feet[i]);
        states[i] = STANCE;
        counts[i] = 0U;
    }

    TEST_ASSERT(init_odometry(cfg) == OK);
    in = make_input_from_world(p_true, 0.05, -0.04, 0.0, imu_offset,
                               world_feet, states, counts, 0.0);
    TEST_ASSERT(reset_odometry(in) == OK);

    for (tick = 1; tick <= 84; ++tick) {
        int phase = (tick - 1) % 12;
        double roll = 0.07 * sin(0.2 * (double)tick);
        double pitch = -0.05 * cos(0.15 * (double)tick);
        double yaw_wrapped;
        double imu_yaw;
        double yaw_err;
        Mat3 rz;

        /* Advance body forward in current heading and rotate continuously past +pi -> -pi */
        yaw_true += 0.045; /* 84 * 0.045 = 3.78 rad (> pi) */
        yaw_wrapped = wrap_angle_rad(yaw_true);
        imu_yaw = wrap_angle_rad(imu_offset + yaw_true);

        p_true.x += 0.015 * cos(yaw_wrapped);
        p_true.y += 0.015 * sin(yaw_wrapped);
        p_true.z = 0.25 + 0.005 * sin(0.3 * (double)tick);

        rz = mat3_r_z(yaw_wrapped);

        /* Trot phases with 2-tick 4-leg double-support transitions:
           phase 0..3:  FL+RR SWING (FR+RL active: N=2)
           phase 4:     all 4 STANCE (FL+RR just landed; FR+RL active: N=2)
           phase 5:     all 4 STANCE (all 4 anchored: N=4)
           phase 6..9:  FR+RL SWING (FL+RR active: N=2)
           phase 10:    all 4 STANCE (FR+RL just landed; FL+RR active: N=2)
           phase 11:    all 4 STANCE (all 4 anchored: N=4) */
        if (phase == 0) {
            states[LEG_FL] = SWING; counts[LEG_FL] += 1U;
            states[LEG_RR] = SWING; counts[LEG_RR] += 1U;
        } else if (phase == 4) {
            states[LEG_FL] = STANCE; counts[LEG_FL] += 1U;
            states[LEG_RR] = STANCE; counts[LEG_RR] += 1U;
            world_feet[LEG_FL] = vec3_add(p_true, mat3_mul_vec3(rz, nominal_body_feet[LEG_FL]));
            world_feet[LEG_FL].z = 0.0;
            world_feet[LEG_RR] = vec3_add(p_true, mat3_mul_vec3(rz, nominal_body_feet[LEG_RR]));
            world_feet[LEG_RR].z = 0.0;
        } else if (phase == 6) {
            states[LEG_FR] = SWING; counts[LEG_FR] += 1U;
            states[LEG_RL] = SWING; counts[LEG_RL] += 1U;
        } else if (phase == 10) {
            states[LEG_FR] = STANCE; counts[LEG_FR] += 1U;
            states[LEG_RL] = STANCE; counts[LEG_RL] += 1U;
            world_feet[LEG_FR] = vec3_add(p_true, mat3_mul_vec3(rz, nominal_body_feet[LEG_FR]));
            world_feet[LEG_FR].z = 0.0;
            world_feet[LEG_RL] = vec3_add(p_true, mat3_mul_vec3(rz, nominal_body_feet[LEG_RL]));
            world_feet[LEG_RL].z = 0.0;
        }

        /* At tick 30 (phase 5, all 4 legs anchored), inject a missed lift-and-land on LEG_FR -> N=3 active */
        if (tick == 30) {
            counts[LEG_FR] += 2U;
            world_feet[LEG_FR] = vec3_add(p_true, mat3_mul_vec3(rz, nominal_body_feet[LEG_FR]));
            world_feet[LEG_FR].z = 0.0;
        }

        in = make_input_from_world(p_true, roll, pitch, yaw_wrapped, imu_yaw,
                                   world_feet, states, counts, 0.02 * (double)tick);

        /* At tick 48 (phase 11, all 4 legs anchored), inject a 0.30 m lateral slip on LEG_RR */
        if (tick == 48) {
            in.foot_pos_body[LEG_RR].y -= 0.30;
        }

        TEST_ASSERT(update_odometry(in) == OK);
        snap = get_pose_snapshot();

        yaw_err = fabs(wrap_angle_rad(snap.yaw - yaw_wrapped));
        TEST_ASSERT_NEAR(snap.x, p_true.x, 1.0e-3);
        TEST_ASSERT_NEAR(snap.y, p_true.y, 1.0e-3);
        TEST_ASSERT_NEAR(snap.z, p_true.z, 1.0e-3);
        TEST_ASSERT(yaw_err < 5.0e-3);
        TEST_ASSERT_NEAR(snap.roll, roll, 1e-15);
        TEST_ASSERT_NEAR(snap.pitch, pitch, 1e-15);
    }

    /* Confirm yaw successfully wrapped past +pi into negative range */
    snap = get_pose_snapshot();
    TEST_ASSERT(snap.yaw < 0.0);
    TEST_ASSERT_NEAR(wrap_angle_rad(snap.yaw - wrap_angle_rad(yaw_true)), 0.0, 5.0e-3);
    return true;
}

int run_odometry_coordinator_tests(void)
{
    int failed_start = g_tests_failed;
    RUN_TEST(test_coordinator_not_initialized_guards);
    RUN_TEST(test_coordinator_invalid_config_and_inputs_preserve_state);
    RUN_TEST(test_coordinator_zero_pose_jump_after_nonzero_reset);
    RUN_TEST(test_coordinator_insufficient_stance_legs_freeze_and_recovery);
    RUN_TEST(test_coordinator_trot_gait_crossing_pi_and_slip);
    return g_tests_failed - failed_start;
}
