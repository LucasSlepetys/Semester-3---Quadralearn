/*
 * Unit tests for internal/luna_projection.cpp:
 *  - TF-Luna 9-byte binary packet parser, resync, checksum, and range/strength bounds
 *  - 20-slot angle history ring buffer and overflow-safe uint64_t interpolation
 *  - 3D ray projection, mount pitch, gravity leveling Ry(pitch)*Rx(roll), floor rejection
 *  - LUNA_MAX_POINTS obstacle point ring buffer wraparound & copy/take semantics
 */
#include "test_common.h"

static const float TEST_PI_F = 3.14159265358979323846f;

static TfLunaParseResult feed_packet(TfLunaParser *p,
                                     const uint8_t pkt[9],
                                     TfLunaFrame *out_frame)
{
    TfLunaParseResult res = TF_LUNA_PARSE_NONE;
    for (int i = 0; i < 9; ++i) {
        res = tf_luna_parse_byte(p, pkt[i], 0.20f, 8.00f, 100U, 65534U, out_frame);
        if (i < 8 && res != TF_LUNA_PARSE_NONE) {
            return res;
        }
    }
    return res;
}

static bool test_tf_luna_valid_decode_and_boundaries(void)
{
    TfLunaParser p;
    TfLunaFrame f;
    uint8_t pkt[9];

    tf_luna_parser_reset(&p);

    /* Nominal valid packet: 150 cm = 1.50 m, strength = 1200. */
    test_make_tf_luna_packet(150U, 1200U, 0, pkt);
    TEST_ASSERT(feed_packet(&p, pkt, &f) == TF_LUNA_PARSE_OK);
    TEST_ASSERT_NEAR(f.distance_m, 1.50, 1e-6);
    TEST_ASSERT(f.strength == 1200U);

    /* Exact lower bounds: 20 cm (0.20 m) and strength 100 must be accepted. */
    test_make_tf_luna_packet(20U, 100U, 0, pkt);
    TEST_ASSERT(feed_packet(&p, pkt, &f) == TF_LUNA_PARSE_OK);
    TEST_ASSERT_NEAR(f.distance_m, 0.20, 1e-6);
    TEST_ASSERT(f.strength == 100U);

    /* Exact upper bounds: 800 cm (8.00 m) and strength 65534 must be accepted. */
    test_make_tf_luna_packet(800U, 65534U, 0, pkt);
    TEST_ASSERT(feed_packet(&p, pkt, &f) == TF_LUNA_PARSE_OK);
    TEST_ASSERT_NEAR(f.distance_m, 8.00, 1e-6);
    TEST_ASSERT(f.strength == 65534U);

    /* Below min range: 19 cm -> OUT_OF_RANGE (checksum still valid). */
    test_make_tf_luna_packet(19U, 500U, 0, pkt);
    TEST_ASSERT(feed_packet(&p, pkt, &f) == TF_LUNA_PARSE_OUT_OF_RANGE);
    TEST_ASSERT_NEAR(f.distance_m, 0.19, 1e-6);

    /* Above max range: 801 cm -> OUT_OF_RANGE. */
    test_make_tf_luna_packet(801U, 500U, 0, pkt);
    TEST_ASSERT(feed_packet(&p, pkt, &f) == TF_LUNA_PARSE_OUT_OF_RANGE);
    TEST_ASSERT_NEAR(f.distance_m, 8.01, 1e-6);

    /* Open space / zero range & zero strength -> OUT_OF_RANGE. */
    test_make_tf_luna_packet(0U, 0U, 0, pkt);
    TEST_ASSERT(feed_packet(&p, pkt, &f) == TF_LUNA_PARSE_OUT_OF_RANGE);
    TEST_ASSERT_NEAR(f.distance_m, 0.0, 1e-6);
    TEST_ASSERT(f.strength == 0U);

    /* Low strength: 99 -> OUT_OF_RANGE. */
    test_make_tf_luna_packet(150U, 99U, 0, pkt);
    TEST_ASSERT(feed_packet(&p, pkt, &f) == TF_LUNA_PARSE_OUT_OF_RANGE);

    /* Saturated ambient strength: 65535 -> OUT_OF_RANGE. */
    test_make_tf_luna_packet(150U, 65535U, 0, pkt);
    TEST_ASSERT(feed_packet(&p, pkt, &f) == TF_LUNA_PARSE_OUT_OF_RANGE);

    /* NULL parser safety and NULL out_frame safety. */
    TEST_ASSERT(tf_luna_parse_byte(NULL, 0x59U, 0.20f, 8.00f, 100U, 65534U, &f) == TF_LUNA_PARSE_NONE);
    test_make_tf_luna_packet(120U, 600U, 0, pkt);
    TEST_ASSERT(feed_packet(&p, pkt, NULL) == TF_LUNA_PARSE_OK);

    return true;
}

static bool test_tf_luna_garbage_resync_and_checksum_errors(void)
{
    TfLunaParser p;
    TfLunaFrame f;
    uint8_t pkt[9];

    tf_luna_parser_reset(&p);

    /* Garbage bytes (including lone 0x59 followed by non-0x59) before a valid frame. */
    const uint8_t garbage[] = {0x00U, 0xAAU, 0x59U, 0x12U, 0xFFU, 0x59U, 0x01U};
    for (size_t i = 0U; i < sizeof(garbage); ++i) {
        TEST_ASSERT(tf_luna_parse_byte(&p, garbage[i], 0.20f, 8.00f, 100U, 65534U, &f) == TF_LUNA_PARSE_NONE);
    }
    test_make_tf_luna_packet(245U, 900U, 0, pkt);
    TEST_ASSERT(feed_packet(&p, pkt, &f) == TF_LUNA_PARSE_OK);
    TEST_ASSERT_NEAR(f.distance_m, 2.45, 1e-6);

    /* Corrupted checksum -> TF_LUNA_PARSE_CHECKSUM_ERR, then immediate recovery on next packet. */
    test_make_tf_luna_packet(300U, 800U, 1, pkt);
    TEST_ASSERT(feed_packet(&p, pkt, &f) == TF_LUNA_PARSE_CHECKSUM_ERR);

    test_make_tf_luna_packet(310U, 850U, 0, pkt);
    TEST_ASSERT(feed_packet(&p, pkt, &f) == TF_LUNA_PARSE_OK);
    TEST_ASSERT_NEAR(f.distance_m, 3.10, 1e-6);

    /* Stray 0x59 immediately before a valid 0x59 0x59 packet -> resync recovers real packet! */
    tf_luna_parser_reset(&p);
    test_make_tf_luna_packet(175U, 700U, 0, pkt);
    uint8_t stream[10];
    stream[0] = 0x59U;
    memcpy(&stream[1], pkt, 9U);

    int saw_checksum_err = 0;
    int saw_ok = 0;
    for (int i = 0; i < 10; ++i) {
        TfLunaParseResult r = tf_luna_parse_byte(&p, stream[i], 0.20f, 8.00f, 100U, 65534U, &f);
        if (r == TF_LUNA_PARSE_CHECKSUM_ERR) {
            saw_checksum_err++;
        } else if (r == TF_LUNA_PARSE_OK) {
            saw_ok++;
        }
    }
    TEST_ASSERT(saw_checksum_err == 1);
    TEST_ASSERT(saw_ok == 1);
    TEST_ASSERT_NEAR(f.distance_m, 1.75, 1e-6);

    return true;
}

static bool test_angle_history_interpolation_and_wraparound(void)
{
    LunaAngleHistory h;
    float angle = 0.0f;

    luna_angle_history_reset(&h);
    TEST_ASSERT(luna_angle_history_interpolate(&h, 1000ULL, &angle) == 0);
    TEST_ASSERT(luna_angle_history_interpolate(NULL, 1000ULL, &angle) == 0);

    /* Non-finite sample ignored. */
    luna_angle_history_push(&h, 1000ULL, (float)test_make_nan());
    TEST_ASSERT(h.count == 0U);

    /* Single sample: clamps for all timestamps. */
    luna_angle_history_push(&h, 10000ULL, 0.25f);
    TEST_ASSERT(luna_angle_history_interpolate(&h, 5000ULL, &angle) == 1);
    TEST_ASSERT_NEAR(angle, 0.25, 1e-6);
    TEST_ASSERT(luna_angle_history_interpolate(&h, 20000ULL, &angle) == 1);
    TEST_ASSERT_NEAR(angle, 0.25, 1e-6);

    /* Overflow-safe large uint64_t timestamps (> 32-bit us, ~115 days uptime). */
    const uint64_t base = 10000000000000ULL;
    luna_angle_history_reset(&h);
    luna_angle_history_push(&h, base + 10000ULL, 0.0f);
    luna_angle_history_push(&h, base + 20000ULL, 1.0f);

    /* Clamp low & clamp high. */
    TEST_ASSERT(luna_angle_history_interpolate(&h, base + 5000ULL, &angle) == 1);
    TEST_ASSERT_NEAR(angle, 0.0, 1e-6);
    TEST_ASSERT(luna_angle_history_interpolate(&h, base + 25000ULL, &angle) == 1);
    TEST_ASSERT_NEAR(angle, 1.0, 1e-6);

    /* Exact midpoint and quarter point. */
    TEST_ASSERT(luna_angle_history_interpolate(&h, base + 15000ULL, &angle) == 1);
    TEST_ASSERT_NEAR(angle, 0.5, 1e-6);
    TEST_ASSERT(luna_angle_history_interpolate(&h, base + 12500ULL, &angle) == 1);
    TEST_ASSERT_NEAR(angle, 0.25, 1e-6);

    /* Zero-span duplicate timestamp updates latest angle cleanly without NaN. */
    luna_angle_history_push(&h, base + 20000ULL, 1.2f);
    TEST_ASSERT(luna_angle_history_interpolate(&h, base + 20000ULL, &angle) == 1);
    TEST_ASSERT_NEAR(angle, 1.2, 1e-6);

    /* Non-monotonic backwards timestamp resets history to preserve monotonic invariant. */
    luna_angle_history_push(&h, base + 5000ULL, -0.4f);
    TEST_ASSERT(h.count == 1U);
    TEST_ASSERT(luna_angle_history_interpolate(&h, base + 5000ULL, &angle) == 1);
    TEST_ASSERT_NEAR(angle, -0.4, 1e-6);
    luna_angle_history_push(&h, base + 15000ULL, 0.6f);
    TEST_ASSERT(luna_angle_history_interpolate(&h, base + 10000ULL, &angle) == 1);
    TEST_ASSERT_NEAR(angle, 0.1, 1e-6);

    /* Wraparound past LUNA_ANGLE_HISTORY_CAP (20 slots): push 35 samples. */
    luna_angle_history_reset(&h);
    for (uint32_t i = 0U; i < 35U; ++i) {
        uint64_t t = base + (uint64_t)i * 10000ULL;
        float a = -1.0f + 0.05f * (float)i;
        luna_angle_history_push(&h, t, a);
    }
    TEST_ASSERT(h.count == (uint32_t)LUNA_ANGLE_HISTORY_CAP);
    /* Retained samples are i = 15..34; oldest is i=15 -> a = -0.25, newest is i=34 -> a = +0.70. */
    TEST_ASSERT(luna_angle_history_interpolate(&h, base + 10ULL * 10000ULL, &angle) == 1);
    TEST_ASSERT_NEAR(angle, -0.25, 1e-5);
    TEST_ASSERT(luna_angle_history_interpolate(&h, base + 40ULL * 10000ULL, &angle) == 1);
    TEST_ASSERT_NEAR(angle, 0.70, 1e-5);
    /* Interpolate between i=24 (a=0.20) and i=25 (a=0.25) at midpoint. */
    TEST_ASSERT(luna_angle_history_interpolate(&h, base + 245000ULL, &angle) == 1);
    TEST_ASSERT_NEAR(angle, 0.225, 1e-5);

    return true;
}

static bool test_projection_level_and_pan_sign(void)
{
    LunaSettings s = test_make_valid_settings();
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    /* Level body, 0 rad pan, dist = 1.0 m:
     * r = 1.0 - 0.020 + 0.0455 = 1.0255
     * xb = 0.2035 + 1.0255 = 1.2290
     * yb = -0.0054
     * zb = -0.023008 + 0.02305 = +0.000042
     */
    TEST_ASSERT(luna_project_point(&s, 1.0f, 0.0f, 0.0f, 0.0f, 0.15f, &x, &y, &z) == 1);
    TEST_ASSERT_NEAR(x, 1.2290, 1e-5);
    TEST_ASSERT_NEAR(y, -0.0054, 1e-5);
    TEST_ASSERT_NEAR(z, 0.000042, 1e-5);

    /* Pan +45 deg (+Y left). */
    float ang = TEST_PI_F * 0.25f;
    float r = 1.0f + s.range_offset_m + s.axis_offset_x_m;
    TEST_ASSERT(luna_project_point(&s, 1.0f, ang, 0.0f, 0.0f, 0.15f, &x, &y, &z) == 1);
    TEST_ASSERT(y > 0.0f);
    TEST_ASSERT_NEAR(x, s.mount_x_m + r * cosf(ang), 1e-5);
    TEST_ASSERT_NEAR(y, s.mount_y_m + r * sinf(ang), 1e-5);

    /* Pan -45 deg (-Y right). */
    TEST_ASSERT(luna_project_point(&s, 1.0f, -ang, 0.0f, 0.0f, 0.15f, &x, &y, &z) == 1);
    TEST_ASSERT(y < 0.0f);
    TEST_ASSERT_NEAR(x, s.mount_x_m + r * cosf(-ang), 1e-5);
    TEST_ASSERT_NEAR(y, s.mount_y_m + r * sinf(-ang), 1e-5);

    return true;
}

static bool test_projection_mount_pitch_and_body_tilt(void)
{
    LunaSettings s = test_make_valid_settings();
    s.mount_pitch_rad = 0.10f; /* Nose pitched down 0.10 rad */

    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float dist = 1.0f;
    float servo = 0.30f;
    float roll = 0.12f;
    float pitch = -0.08f; /* Nose pitched up 0.08 rad */
    float h_body = 0.20f;

    /* Independent double-precision reference using Ry(pitch) * Rx(roll). */
    double r = (double)dist + (double)s.range_offset_m + (double)s.axis_offset_x_m;
    double rx = r * cos((double)servo);
    double ry = r * sin((double)servo);
    double rz = (double)s.axis_offset_z_m;

    double cm = cos((double)s.mount_pitch_rad);
    double sm = sin((double)s.mount_pitch_rad);
    double xb = (double)s.mount_x_m + rx * cm + rz * sm;
    double yb = (double)s.mount_y_m + ry;
    double zb = (double)s.mount_z_m - rx * sm + rz * cm;

    double cr = cos((double)roll);
    double sr = sin((double)roll);
    double y1 = yb * cr - zb * sr;
    double z1 = yb * sr + zb * cr;

    double cp = cos((double)pitch);
    double sp = sin((double)pitch);
    double exp_x = xb * cp + z1 * sp;
    double exp_y = y1;
    double exp_z = -xb * sp + z1 * cp;

    TEST_ASSERT(luna_project_point(&s, dist, servo, roll, pitch, h_body, &x, &y, &z) == 1);
    TEST_ASSERT_NEAR(x, exp_x, 1e-5);
    TEST_ASSERT_NEAR(y, exp_y, 1e-5);
    TEST_ASSERT_NEAR(z, exp_z, 1e-5);

    /* Confirm positive mount pitch lowers z_level compared to mount_pitch_rad = 0. */
    float x0 = 0.0f;
    float y0 = 0.0f;
    float z0 = 0.0f;
    s.mount_pitch_rad = 0.0f;
    TEST_ASSERT(luna_project_point(&s, dist, 0.0f, 0.0f, 0.0f, h_body, &x0, &y0, &z0) == 1);
    s.mount_pitch_rad = 0.05f;
    TEST_ASSERT(luna_project_point(&s, dist, 0.0f, 0.0f, 0.0f, h_body, &x, &y, &z) == 1);
    TEST_ASSERT(z < z0);

    return true;
}

static bool test_projection_floor_rejection_and_nonfinite(void)
{
    LunaSettings s = test_make_valid_settings();
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    /* Steep nose-down pitch (+0.20 rad) at 1.0 m hits below floor (z + 0.15 < 0.03) -> rejected. */
    TEST_ASSERT(luna_project_point(&s, 1.0f, 0.0f, 0.0f, 0.20f, 0.15f, &x, &y, &z) == 0);

    /* Closer obstacle (0.30 m) at same +0.20 rad pitch stays above floor -> accepted. */
    TEST_ASSERT(luna_project_point(&s, 0.30f, 0.0f, 0.0f, 0.20f, 0.15f, &x, &y, &z) == 1);
    TEST_ASSERT((z + 0.15f) > s.floor_margin_m);

    /* Exact boundary z_level + h_body == floor_margin_m -> rejected. */
    s.mount_z_m = 0.0f;
    s.axis_offset_z_m = 0.0f;
    s.floor_margin_m = 0.03f;
    TEST_ASSERT(luna_project_point(&s, 1.0f, 0.0f, 0.0f, 0.0f, 0.03f, &x, &y, &z) == 0);
    TEST_ASSERT(luna_project_point(&s, 1.0f, 0.0f, 0.0f, 0.0f, 0.031f, &x, &y, &z) == 1);

    /* Non-finite, negative range, and NULL outputs -> rejected. */
    float nan_f = (float)test_make_nan();
    float inf_f = (float)test_make_inf();
    TEST_ASSERT(luna_project_point(&s, -0.1f, 0.0f, 0.0f, 0.0f, 0.15f, &x, &y, NULL) == 0);
    TEST_ASSERT(luna_project_point(&s, nan_f, 0.0f, 0.0f, 0.0f, 0.15f, &x, &y, NULL) == 0);
    TEST_ASSERT(luna_project_point(&s, 1.0f, nan_f, 0.0f, 0.0f, 0.15f, &x, &y, NULL) == 0);
    TEST_ASSERT(luna_project_point(&s, 1.0f, 0.0f, inf_f, 0.0f, 0.15f, &x, &y, NULL) == 0);
    TEST_ASSERT(luna_project_point(&s, 1.0f, 0.0f, 0.0f, -inf_f, 0.15f, &x, &y, NULL) == 0);
    TEST_ASSERT(luna_project_point(&s, 1.0f, 0.0f, 0.0f, 0.0f, nan_f, &x, &y, NULL) == 0);
    TEST_ASSERT(luna_project_point(NULL, 1.0f, 0.0f, 0.0f, 0.0f, 0.15f, &x, &y, NULL) == 0);
    TEST_ASSERT(luna_project_point(&s, 1.0f, 0.0f, 0.0f, 0.0f, 0.15f, NULL, &y, NULL) == 0);

    return true;
}

static bool test_point_buffer_wraparound_and_take(void)
{
    LunaPointBuffer buf;
    luna_point_buffer_clear(&buf);

    /* Non-finite point rejected. */
    LunaPoint bad = {(float)test_make_nan(), 0.0f, 100ULL};
    luna_point_buffer_push(&buf, &bad);
    TEST_ASSERT(buf.count == 0U);

    /* Push LUNA_MAX_POINTS + 10 (42) points -> newest 32 (indices 10..41) retained oldest-to-newest. */
    for (uint32_t i = 0U; i < (uint32_t)LUNA_MAX_POINTS + 10U; ++i) {
        LunaPoint pt;
        pt.x_m = (float)i;
        pt.y_m = -(float)i;
        pt.sampled_at_us = 1000ULL + (uint64_t)i;
        luna_point_buffer_push(&buf, &pt);
    }
    TEST_ASSERT(buf.count == (uint32_t)LUNA_MAX_POINTS);

    /* Non-destructive copy twice yields identical results. */
    LunaPoint copy1[LUNA_MAX_POINTS];
    LunaPoint copy2[LUNA_MAX_POINTS];
    TEST_ASSERT(luna_point_buffer_copy(&buf, copy1, (uint32_t)LUNA_MAX_POINTS) == (uint32_t)LUNA_MAX_POINTS);
    TEST_ASSERT(luna_point_buffer_copy(&buf, copy2, (uint32_t)LUNA_MAX_POINTS) == (uint32_t)LUNA_MAX_POINTS);
    for (uint32_t i = 0U; i < (uint32_t)LUNA_MAX_POINTS; ++i) {
        TEST_ASSERT_NEAR(copy1[i].x_m, (double)(i + 10U), 1e-6);
        TEST_ASSERT_NEAR(copy2[i].x_m, (double)(i + 10U), 1e-6);
        TEST_ASSERT(copy1[i].sampled_at_us == 1010ULL + (uint64_t)i);
    }

    /* Partial take drains oldest 10 (10..19), leaving 22 (20..41). */
    LunaPoint taken[LUNA_MAX_POINTS];
    TEST_ASSERT(luna_point_buffer_take(&buf, taken, 10U) == 10U);
    for (uint32_t i = 0U; i < 10U; ++i) {
        TEST_ASSERT_NEAR(taken[i].x_m, (double)(i + 10U), 1e-6);
    }
    TEST_ASSERT(buf.count == 22U);

    /* Second take drains remaining 22 (20..41), leaving 0. */
    TEST_ASSERT(luna_point_buffer_take(&buf, taken, (uint32_t)LUNA_MAX_POINTS) == 22U);
    for (uint32_t i = 0U; i < 22U; ++i) {
        TEST_ASSERT_NEAR(taken[i].x_m, (double)(i + 20U), 1e-6);
    }
    TEST_ASSERT(buf.count == 0U);
    TEST_ASSERT(luna_point_buffer_take(&buf, taken, (uint32_t)LUNA_MAX_POINTS) == 0U);

    /* Expiry evicts stale and future-timestamped front entries while retaining fresh ones. */
    LunaPoint p1 = {1.0f, 0.0f, 100000ULL};
    LunaPoint p2 = {2.0f, 0.0f, 200000ULL};
    LunaPoint p3 = {3.0f, 0.0f, 350000ULL};
    luna_point_buffer_push(&buf, &p1);
    luna_point_buffer_push(&buf, &p2);
    luna_point_buffer_push(&buf, &p3);
    /* At now=450000, max_age=250000: p1 (age 350000) expires; p2 (exact 250000) and p3 (100000) stay. */
    luna_point_buffer_expire(&buf, 450000ULL, 250000ULL);
    TEST_ASSERT(buf.count == 2U);
    TEST_ASSERT(luna_point_buffer_copy(&buf, copy1, 4U) == 2U);
    TEST_ASSERT_NEAR(copy1[0].x_m, 2.0, 1e-6);
    TEST_ASSERT_NEAR(copy1[1].x_m, 3.0, 1e-6);
    /* Non-monotonic now_us < oldest sampled_at_us expires future-stamped points. */
    luna_point_buffer_expire(&buf, 100000ULL, 250000ULL);
    TEST_ASSERT(buf.count == 0U);

    return true;
}

void run_luna_projection_tests(void)
{
    RUN_TEST(test_tf_luna_valid_decode_and_boundaries);
    RUN_TEST(test_tf_luna_garbage_resync_and_checksum_errors);
    RUN_TEST(test_angle_history_interpolation_and_wraparound);
    RUN_TEST(test_projection_level_and_pan_sign);
    RUN_TEST(test_projection_mount_pitch_and_body_tilt);
    RUN_TEST(test_projection_floor_rejection_and_nonfinite);
    RUN_TEST(test_point_buffer_wraparound_and_take);
}
