#include "test_common.h"
#include "anchor_manager/anchor_manager.h"

static bool test_anchor_clear_and_null_safe(void)
{
    AnchorManager mgr;
    int i;

    anchor_manager_clear(NULL);

    for (i = 0; i < NUM_LEGS; ++i)
    {
        mgr.anchors[i] = vec3_make(1.0 + (double)i, -2.0, 3.0);
        mgr.anchor_valid[i] = true;
        mgr.prev_transition_count[i] = (uint32_t)(10 + i);
    }

    anchor_manager_clear(&mgr);

    for (i = 0; i < NUM_LEGS; ++i)
    {
        TEST_ASSERT(!mgr.anchor_valid[i]);
        TEST_ASSERT(mgr.prev_transition_count[i] == 0U);
        TEST_ASSERT_VEC3_NEAR(mgr.anchors[i], vec3_make(0.0, 0.0, 0.0), 1e-15);
    }
    return true;
}

static bool test_anchor_reset_all_stance_with_tilt(void)
{
    AnchorManager mgr;
    double roll = 0.20;
    double pitch = -0.15;
    Vec3 feet[NUM_LEGS];
    LegContactState states[NUM_LEGS];
    uint32_t counts[NUM_LEGS];
    double z0;
    double sum_neg_z = 0.0;
    int i;

    feet[LEG_FL] = vec3_make(0.22, 0.14, -0.26);
    feet[LEG_FR] = vec3_make(0.21, -0.16, -0.24);
    feet[LEG_RL] = vec3_make(-0.19, 0.15, -0.25);
    feet[LEG_RR] = vec3_make(-0.20, -0.14, -0.27);
    counts[LEG_FL] = 5U;
    counts[LEG_FR] = 12U;
    counts[LEG_RL] = 3U;
    counts[LEG_RR] = 8U;
    for (i = 0; i < NUM_LEGS; ++i)
    {
        states[i] = STANCE;
    }

    z0 = anchor_manager_reset(&mgr, roll, pitch, feet, states, counts);

    for (i = 0; i < NUM_LEGS; ++i)
    {
        Vec3 lf = level_foot_vector(roll, pitch, feet[i]);
        sum_neg_z += -lf.z;
    }
    TEST_ASSERT_NEAR(z0, sum_neg_z / 4.0, 1e-12);

    for (i = 0; i < NUM_LEGS; ++i)
    {
        Vec3 lf = level_foot_vector(roll, pitch, feet[i]);
        Vec3 expected_anchor = vec3_add(vec3_make(0.0, 0.0, z0), lf);
        TEST_ASSERT(mgr.anchor_valid[i]);
        TEST_ASSERT(mgr.prev_transition_count[i] == counts[i]);
        TEST_ASSERT_VEC3_NEAR(mgr.anchors[i], expected_anchor, 1e-12);
    }
    return true;
}

static bool test_anchor_reset_partial_and_zero_stance(void)
{
    AnchorManager mgr;
    Vec3 feet[NUM_LEGS];
    LegContactState states[NUM_LEGS];
    uint32_t counts[NUM_LEGS];
    double z0;
    int i;

    feet[LEG_FL] = vec3_make(0.20, 0.15, -0.24);
    feet[LEG_FR] = vec3_make(0.20, -0.15, -0.10);
    feet[LEG_RL] = vec3_make(-0.20, 0.15, -0.12);
    feet[LEG_RR] = vec3_make(-0.20, -0.15, -0.28);
    states[LEG_FL] = STANCE;
    states[LEG_FR] = SWING;
    states[LEG_RL] = SWING;
    states[LEG_RR] = STANCE;
    counts[LEG_FL] = 1U;
    counts[LEG_FR] = 2U;
    counts[LEG_RL] = 3U;
    counts[LEG_RR] = 4U;

    z0 = anchor_manager_reset(&mgr, 0.0, 0.0, feet, states, counts);
    TEST_ASSERT_NEAR(z0, 0.26, 1e-12);
    TEST_ASSERT(mgr.anchor_valid[LEG_FL]);
    TEST_ASSERT(!mgr.anchor_valid[LEG_FR]);
    TEST_ASSERT(!mgr.anchor_valid[LEG_RL]);
    TEST_ASSERT(mgr.anchor_valid[LEG_RR]);
    TEST_ASSERT_VEC3_NEAR(mgr.anchors[LEG_FL], vec3_make(0.20, 0.15, 0.02), 1e-12);
    TEST_ASSERT_VEC3_NEAR(mgr.anchors[LEG_RR], vec3_make(-0.20, -0.15, -0.02), 1e-12);
    TEST_ASSERT_VEC3_NEAR(mgr.anchors[LEG_FR], vec3_make(0.0, 0.0, 0.0), 1e-15);
    TEST_ASSERT_VEC3_NEAR(mgr.anchors[LEG_RL], vec3_make(0.0, 0.0, 0.0), 1e-15);
    for (i = 0; i < NUM_LEGS; ++i)
    {
        TEST_ASSERT(mgr.prev_transition_count[i] == counts[i]);
    }

    for (i = 0; i < NUM_LEGS; ++i)
    {
        states[i] = SWING;
        counts[i] = (uint32_t)(20 + i);
    }
    z0 = anchor_manager_reset(&mgr, 0.1, -0.2, feet, states, counts);
    TEST_ASSERT_NEAR(z0, 0.0, 1e-15);
    for (i = 0; i < NUM_LEGS; ++i)
    {
        TEST_ASSERT(!mgr.anchor_valid[i]);
        TEST_ASSERT(mgr.prev_transition_count[i] == counts[i]);
        TEST_ASSERT_VEC3_NEAR(mgr.anchors[i], vec3_make(0.0, 0.0, 0.0), 1e-15);
    }
    return true;
}

static bool test_swing_deletion_and_landing_tick_lifecycle(void)
{
    AnchorManager mgr;
    Vec3 feet[NUM_LEGS];
    LegContactState states[NUM_LEGS];
    uint32_t counts[NUM_LEGS];
    bool active[NUM_LEGS];
    Vec3 fl_anchor_orig;
    Vec3 body_pos_1;
    Mat3 o_r_b_1;
    Vec3 expected_fr_anchor;
    int active_count;
    int i;

    feet[LEG_FL] = vec3_make(0.20, 0.15, -0.25);
    feet[LEG_FR] = vec3_make(0.20, -0.15, -0.25);
    feet[LEG_RL] = vec3_make(-0.20, 0.15, -0.25);
    feet[LEG_RR] = vec3_make(-0.20, -0.15, -0.25);
    for (i = 0; i < NUM_LEGS; ++i)
    {
        states[i] = STANCE;
        counts[i] = 0U;
    }

    anchor_manager_reset(&mgr, 0.0, 0.0, feet, states, counts);
    fl_anchor_orig = mgr.anchors[LEG_FL];

    /* Tick 1: FR lifts to SWING; existing anchors must not be overwritten */
    states[LEG_FR] = SWING;
    counts[LEG_FR] = 1U;
    active_count = anchor_manager_prepare_tick(&mgr, states, counts, active);
    TEST_ASSERT(active_count == 3);
    TEST_ASSERT(active[LEG_FL]);
    TEST_ASSERT(!active[LEG_FR]);
    TEST_ASSERT(active[LEG_RL]);
    TEST_ASSERT(active[LEG_RR]);
    TEST_ASSERT(!mgr.anchor_valid[LEG_FR]);

    body_pos_1 = vec3_make(0.10, 0.02, 0.25);
    o_r_b_1 = mat3_o_r_b(0.05, -0.03, 0.40);
    feet[LEG_FL] = vec3_make(0.10, 0.15, -0.25);
    anchor_manager_finalize_tick(&mgr, body_pos_1, o_r_b_1, feet, states, counts);
    TEST_ASSERT(!mgr.anchor_valid[LEG_FR]);
    TEST_ASSERT(mgr.prev_transition_count[LEG_FR] == 1U);
    TEST_ASSERT_VEC3_NEAR(mgr.anchors[LEG_FL], fl_anchor_orig, 1e-12);

    /* Tick 2: FR lands (STANCE) - excluded on landing tick, anchored at finalize */
    states[LEG_FR] = STANCE;
    counts[LEG_FR] = 2U;
    feet[LEG_FR] = vec3_make(0.24, -0.14, -0.25);
    active_count = anchor_manager_prepare_tick(&mgr, states, counts, active);
    TEST_ASSERT(active_count == 3);
    TEST_ASSERT(!active[LEG_FR]);
    TEST_ASSERT(!mgr.anchor_valid[LEG_FR]);

    anchor_manager_finalize_tick(&mgr, body_pos_1, o_r_b_1, feet, states, counts);
    expected_fr_anchor = vec3_add(body_pos_1, mat3_mul_vec3(o_r_b_1, feet[LEG_FR]));
    TEST_ASSERT(mgr.anchor_valid[LEG_FR]);
    TEST_ASSERT(mgr.prev_transition_count[LEG_FR] == 2U);
    TEST_ASSERT_VEC3_NEAR(mgr.anchors[LEG_FR], expected_fr_anchor, 1e-12);

    /* Tick 3: FR now active in stance */
    active_count = anchor_manager_prepare_tick(&mgr, states, counts, active);
    TEST_ASSERT(active_count == 4);
    TEST_ASSERT(active[LEG_FR]);
    return true;
}

static bool test_missed_lift_and_land_transition_count_jump(void)
{
    AnchorManager mgr;
    Vec3 feet[NUM_LEGS];
    LegContactState states[NUM_LEGS];
    uint32_t counts[NUM_LEGS];
    bool active[NUM_LEGS];
    Vec3 body_pos;
    Mat3 o_r_b;
    Vec3 old_rl_anchor;
    Vec3 new_rl_anchor;
    int active_count;
    int i;

    feet[LEG_FL] = vec3_make(0.20, 0.15, -0.25);
    feet[LEG_FR] = vec3_make(0.20, -0.15, -0.25);
    feet[LEG_RL] = vec3_make(-0.20, 0.15, -0.25);
    feet[LEG_RR] = vec3_make(-0.20, -0.15, -0.25);
    counts[LEG_FL] = 10U;
    counts[LEG_FR] = 20U;
    counts[LEG_RL] = 30U;
    counts[LEG_RR] = 40U;
    for (i = 0; i < NUM_LEGS; ++i)
    {
        states[i] = STANCE;
    }

    anchor_manager_reset(&mgr, 0.0, 0.0, feet, states, counts);
    old_rl_anchor = mgr.anchors[LEG_RL];

    /* RL remains STANCE, but transition_count jumped 30 -> 32 (missed lift & land) */
    counts[LEG_RL] = 32U;
    feet[LEG_RL] = vec3_make(-0.12, 0.16, -0.25);

    active_count = anchor_manager_prepare_tick(&mgr, states, counts, active);
    TEST_ASSERT(active_count == 3);
    TEST_ASSERT(active[LEG_FL]);
    TEST_ASSERT(active[LEG_FR]);
    TEST_ASSERT(!active[LEG_RL]);
    TEST_ASSERT(active[LEG_RR]);
    TEST_ASSERT(!mgr.anchor_valid[LEG_RL]);

    body_pos = vec3_make(0.55, -0.10, 0.26);
    o_r_b = mat3_o_r_b(0.0, 0.0, 0.25);
    anchor_manager_finalize_tick(&mgr, body_pos, o_r_b, feet, states, counts);

    new_rl_anchor = vec3_add(body_pos, mat3_mul_vec3(o_r_b, feet[LEG_RL]));
    TEST_ASSERT(mgr.anchor_valid[LEG_RL]);
    TEST_ASSERT(mgr.prev_transition_count[LEG_RL] == 32U);
    TEST_ASSERT_VEC3_NEAR(mgr.anchors[LEG_RL], new_rl_anchor, 1e-12);
    TEST_ASSERT(vec3_norm(vec3_sub(mgr.anchors[LEG_RL], old_rl_anchor)) > 0.4);

    /* Next tick: RL is active again with the new anchor */
    active_count = anchor_manager_prepare_tick(&mgr, states, counts, active);
    TEST_ASSERT(active_count == 4);
    TEST_ASSERT(active[LEG_RL]);
    return true;
}

int run_anchor_manager_tests(void)
{
    int failed_start = g_tests_failed;
    RUN_TEST(test_anchor_clear_and_null_safe);
    RUN_TEST(test_anchor_reset_all_stance_with_tilt);
    RUN_TEST(test_anchor_reset_partial_and_zero_stance);
    RUN_TEST(test_swing_deletion_and_landing_tick_lifecycle);
    RUN_TEST(test_missed_lift_and_land_transition_count_jump);
    return g_tests_failed - failed_start;
}
