/*
 * Executed runtime unit tests for Communication/src/internal/luna_protocol.cpp:
 *  - All 4 commands: get_snapshot, start_sweep, stop_sweep, set_angle
 *  - Parameter validation (missing/unexpected/wrong-type/non-finite/OOB -> COMM_BAD_PARAMS)
 *  - Uninitialized vs HW init error consistency (LUNA_NOT_INITIALIZED vs LUNA_HW_ERROR)
 *  - 1 mm (3-decimal) point rounding, 4-decimal servo_angle_rad rounding, -0.0 normalization
 *  - Lossless post-encode point draining & OOM leak-free failure injection
 *  - Wire JSON emission helper for end-to-end verification with RPi Esp32Interface._poll_luna()
 */
#include "test_common.h"
#include "host_cjson.h"
#include "internal/luna_protocol.h"

static bool assert_str_field(const cJSON *obj, const char *key, const char *expected)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (!cJSON_IsString(item) || item->valuestring == NULL) {
        return false;
    }
    return strcmp(item->valuestring, expected) == 0;
}

static bool test_protocol_envelope_and_uninitialized(void)
{
    mock_luna_hw_reset();
    host_cjson_reset_stats();

    /* Reset service into uninitialized state using default fail-closed settings. */
    LunaSettings def = luna_settings_default();
    TEST_ASSERT(luna_service_initialize(&def) == 0);

    cJSON *empty = cJSON_CreateObject();
    cJSON *arr = cJSON_CreateArray();
    cJSON *data = NULL;

    /* NULL/unknown command, NULL data, NULL/non-object params. */
    TEST_ASSERT(strcmp(luna_protocol_handle("get_snapshot", empty, 1000ULL, NULL), "COMM_REPLY_ENCODING_FAILED") == 0);
    TEST_ASSERT(strcmp(luna_protocol_handle(NULL, empty, 1000ULL, &data), "COMM_UNKNOWN_COMMAND") == 0);
    TEST_ASSERT(data == NULL);
    TEST_ASSERT(strcmp(luna_protocol_handle("bogus", empty, 1000ULL, &data), "COMM_UNKNOWN_COMMAND") == 0);
    TEST_ASSERT(strcmp(luna_protocol_handle("get_snapshot", NULL, 1000ULL, &data), "COMM_BAD_PARAMS") == 0);
    TEST_ASSERT(strcmp(luna_protocol_handle("get_snapshot", arr, 1000ULL, &data), "COMM_BAD_PARAMS") == 0);

    /* Unexpected parameter on zero-param commands -> COMM_BAD_PARAMS. */
    cJSON *extra = cJSON_CreateObject();
    cJSON_AddNumberToObject(extra, "foo", 1.0);
    TEST_ASSERT(strcmp(luna_protocol_handle("get_snapshot", extra, 1000ULL, &data), "COMM_BAD_PARAMS") == 0);
    TEST_ASSERT(strcmp(luna_protocol_handle("start_sweep", extra, 1000ULL, &data), "COMM_BAD_PARAMS") == 0);
    TEST_ASSERT(strcmp(luna_protocol_handle("stop_sweep", extra, 1000ULL, &data), "COMM_BAD_PARAMS") == 0);

    /* Uninitialized get_snapshot succeeds with UNAVAILABLE / UNINITIALIZED / age_us:null / points_xy_m:[]. */
    TEST_ASSERT(luna_protocol_handle("get_snapshot", empty, 50000ULL, &data) == NULL);
    TEST_ASSERT(data != NULL);
    TEST_ASSERT(assert_str_field(data, "quality", "UNAVAILABLE"));
    TEST_ASSERT(assert_str_field(data, "status", "UNINITIALIZED"));
    TEST_ASSERT(cJSON_IsNull(cJSON_GetObjectItemCaseSensitive(data, "age_us")));
    TEST_ASSERT(cJSON_IsNull(cJSON_GetObjectItemCaseSensitive(data, "servo_angle_rad")));
    TEST_ASSERT(cJSON_IsFalse(cJSON_GetObjectItemCaseSensitive(data, "sweeping")));
    TEST_ASSERT(cJSON_IsArray(cJSON_GetObjectItemCaseSensitive(data, "points_xy_m")));
    TEST_ASSERT(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(data, "points_xy_m")) == 0);
    cJSON_Delete(data);
    data = NULL;

    /* Control commands while uninitialized consistently return LUNA_NOT_INITIALIZED. */
    cJSON *ang0 = cJSON_CreateObject();
    cJSON_AddNumberToObject(ang0, "angle_rad", 0.0);
    TEST_ASSERT(strcmp(luna_protocol_handle("start_sweep", empty, 50000ULL, &data), "LUNA_NOT_INITIALIZED") == 0);
    TEST_ASSERT(strcmp(luna_protocol_handle("stop_sweep", empty, 50000ULL, &data), "LUNA_NOT_INITIALIZED") == 0);
    TEST_ASSERT(strcmp(luna_protocol_handle("set_angle", ang0, 50000ULL, &data), "LUNA_NOT_INITIALIZED") == 0);

    /* After HW init failure (UART init fail), ALL THREE control commands consistently return LUNA_HW_ERROR! */
    mock_uart_set_init_fail(1);
    LunaSettings valid = test_make_valid_settings();
    TEST_ASSERT(luna_service_initialize(&valid) == 0);
    TEST_ASSERT(strcmp(luna_protocol_handle("start_sweep", empty, 60000ULL, &data), "LUNA_HW_ERROR") == 0);
    TEST_ASSERT(strcmp(luna_protocol_handle("stop_sweep", empty, 60000ULL, &data), "LUNA_HW_ERROR") == 0);
    TEST_ASSERT(strcmp(luna_protocol_handle("set_angle", ang0, 60000ULL, &data), "LUNA_HW_ERROR") == 0);

    /* HW init failure snapshot reports READ_ERROR / HW_ERROR and age_us:null (no frames received yet). */
    TEST_ASSERT(luna_protocol_handle("get_snapshot", empty, 60000ULL, &data) == NULL);
    TEST_ASSERT(assert_str_field(data, "quality", "READ_ERROR"));
    TEST_ASSERT(assert_str_field(data, "status", "HW_ERROR"));
    TEST_ASSERT(cJSON_IsNull(cJSON_GetObjectItemCaseSensitive(data, "age_us")));
    TEST_ASSERT(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(data, "points_xy_m")) == 0);
    cJSON_Delete(data);
    data = NULL;

    cJSON_Delete(empty);
    cJSON_Delete(arr);
    cJSON_Delete(extra);
    cJSON_Delete(ang0);
    TEST_ASSERT(host_cjson_live_allocs() == 0);
    return true;
}

static bool test_protocol_get_snapshot_draining_and_open_space(void)
{
    mock_luna_hw_reset();
    host_cjson_reset_stats();

    LunaSettings s = test_make_valid_settings();
    s.min_point_interval_us = 0ULL;
    TEST_ASSERT(luna_service_initialize(&s) == 1);

    cJSON *empty = cJSON_CreateObject();
    cJSON *data = NULL;
    LocomotionStatus walk = test_make_walking(0.15, true);
    ImuSnapshot imu = test_make_imu(0.0, 0.0, 1000000ULL);

    /* Push 2 valid obstacle packets at t=1,000,000 us. */
    mock_uart_push_packet(100U, 1000U, 0);
    mock_uart_push_packet(200U, 1000U, 0);
    luna_service_update(&imu, &walk, 1000000ULL);

    /* start_sweep must NOT drain buffered obstacle points and must return points_xy_m: []. */
    TEST_ASSERT(luna_protocol_handle("start_sweep", empty, 1002000ULL, &data) == NULL);
    TEST_ASSERT(cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(data, "sweeping")));
    TEST_ASSERT(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(data, "points_xy_m")) == 0);
    cJSON_Delete(data);
    data = NULL;

    /* get_snapshot at t=1,005,678 us returns age_us=5678 and both obstacle points, then drains them. */
    TEST_ASSERT(luna_protocol_handle("get_snapshot", empty, 1005678ULL, &data) == NULL);
    TEST_ASSERT(assert_str_field(data, "quality", "VALID"));
    TEST_ASSERT(assert_str_field(data, "status", "OK"));
    TEST_ASSERT_NEAR(cJSON_GetObjectItemCaseSensitive(data, "timestamp_us")->valuedouble, 1005678.0, 1e-6);
    TEST_ASSERT_NEAR(cJSON_GetObjectItemCaseSensitive(data, "sampled_at_us")->valuedouble, 1000000.0, 1e-6);
    TEST_ASSERT_NEAR(cJSON_GetObjectItemCaseSensitive(data, "age_us")->valuedouble, 5678.0, 1e-6);
    TEST_ASSERT_NEAR(cJSON_GetObjectItemCaseSensitive(data, "servo_angle_rad")->valuedouble, 0.0, 1e-5);
    TEST_ASSERT(cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(data, "sweeping")));

    const cJSON *pts = cJSON_GetObjectItemCaseSensitive(data, "points_xy_m");
    TEST_ASSERT(cJSON_GetArraySize(pts) == 2);
    const cJSON *pt0 = cJSON_GetArrayItem(pts, 0);
    const cJSON *pt1 = cJSON_GetArrayItem(pts, 1);
    TEST_ASSERT(cJSON_GetArraySize(pt0) == 2);
    TEST_ASSERT(cJSON_GetArraySize(pt1) == 2);
    TEST_ASSERT_NEAR(cJSON_GetArrayItem(pt0, 0)->valuedouble, 1.229, 1e-12);
    TEST_ASSERT_NEAR(cJSON_GetArrayItem(pt0, 1)->valuedouble, -0.005, 1e-12);
    TEST_ASSERT_NEAR(cJSON_GetArrayItem(pt1, 0)->valuedouble, 2.229, 1e-12);
    cJSON_Delete(data);
    data = NULL;

    /* Second get_snapshot sees 0 points (already drained) while still VALID / OK. */
    TEST_ASSERT(luna_protocol_handle("get_snapshot", empty, 1010000ULL, &data) == NULL);
    TEST_ASSERT(assert_str_field(data, "quality", "VALID"));
    TEST_ASSERT(assert_str_field(data, "status", "OK"));
    TEST_ASSERT_NEAR(cJSON_GetObjectItemCaseSensitive(data, "age_us")->valuedouble, 10000.0, 1e-6);
    TEST_ASSERT(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(data, "points_xy_m")) == 0);
    cJSON_Delete(data);
    data = NULL;

    /* Future sampled_at_us (now_us < sampled_at_us) reports age_us: null. */
    TEST_ASSERT(luna_protocol_handle("get_snapshot", empty, 999999ULL, &data) == NULL);
    TEST_ASSERT(cJSON_IsNull(cJSON_GetObjectItemCaseSensitive(data, "age_us")));
    cJSON_Delete(data);
    data = NULL;

    /* Open-space packet at t=1,100,000 us -> VALID / OK / age_us=2000 / points_xy_m:[]. */
    imu = test_make_imu(0.0, 0.0, 1100000ULL);
    mock_uart_push_packet(0U, 0U, 0);
    luna_service_update(&imu, &walk, 1100000ULL);
    TEST_ASSERT(luna_protocol_handle("get_snapshot", empty, 1102000ULL, &data) == NULL);
    TEST_ASSERT(assert_str_field(data, "quality", "VALID"));
    TEST_ASSERT(assert_str_field(data, "status", "OK"));
    TEST_ASSERT_NEAR(cJSON_GetObjectItemCaseSensitive(data, "age_us")->valuedouble, 2000.0, 1e-6);
    TEST_ASSERT(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(data, "points_xy_m")) == 0);
    cJSON_Delete(data);
    data = NULL;

    /* ADC fault after valid frames -> READ_ERROR / HW_ERROR, servo_angle_rad:null, points_xy_m:[], valid age_us. */
    mock_servo_set_pot_fail(1);
    imu = test_make_imu(0.0, 0.0, 1110000ULL);
    luna_service_update(&imu, &walk, 1110000ULL);
    TEST_ASSERT(luna_protocol_handle("get_snapshot", empty, 1115000ULL, &data) == NULL);
    TEST_ASSERT(assert_str_field(data, "quality", "READ_ERROR"));
    TEST_ASSERT(assert_str_field(data, "status", "HW_ERROR"));
    TEST_ASSERT(cJSON_IsNull(cJSON_GetObjectItemCaseSensitive(data, "servo_angle_rad")));
    TEST_ASSERT_NEAR(cJSON_GetObjectItemCaseSensitive(data, "age_us")->valuedouble, 15000.0, 1e-6);
    TEST_ASSERT(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(data, "points_xy_m")) == 0);
    cJSON_Delete(data);
    data = NULL;

    cJSON_Delete(empty);
    TEST_ASSERT(host_cjson_live_allocs() == 0);
    return true;
}

static bool test_protocol_set_angle_validation_and_recovery(void)
{
    mock_luna_hw_reset();
    host_cjson_reset_stats();

    LunaSettings s = test_make_valid_settings();
    s.min_point_interval_us = 0ULL;
    TEST_ASSERT(luna_service_initialize(&s) == 1);

    cJSON *empty = cJSON_CreateObject();
    cJSON *data = NULL;

    /* Start sweeping so we verify invalid set_angle calls never disrupt sweeping. */
    TEST_ASSERT(luna_protocol_handle("start_sweep", empty, 10000ULL, &data) == NULL);
    cJSON_Delete(data);
    data = NULL;

    /* Missing angle_rad ({}) -> COMM_BAD_PARAMS. */
    TEST_ASSERT(strcmp(luna_protocol_handle("set_angle", empty, 20000ULL, &data), "COMM_BAD_PARAMS") == 0);

    /* Wrong key name -> COMM_BAD_PARAMS. */
    cJSON *p = cJSON_CreateObject();
    cJSON_AddNumberToObject(p, "angle", 0.0);
    TEST_ASSERT(strcmp(luna_protocol_handle("set_angle", p, 20000ULL, &data), "COMM_BAD_PARAMS") == 0);
    cJSON_Delete(p);

    /* Extra unexpected key -> COMM_BAD_PARAMS. */
    p = cJSON_CreateObject();
    cJSON_AddNumberToObject(p, "angle_rad", 0.0);
    cJSON_AddNumberToObject(p, "extra", 1.0);
    TEST_ASSERT(strcmp(luna_protocol_handle("set_angle", p, 20000ULL, &data), "COMM_BAD_PARAMS") == 0);
    cJSON_Delete(p);

    /* Wrong value types (string, bool, null) -> COMM_BAD_PARAMS. */
    p = cJSON_CreateObject();
    cJSON_AddStringToObject(p, "angle_rad", "0.0");
    TEST_ASSERT(strcmp(luna_protocol_handle("set_angle", p, 20000ULL, &data), "COMM_BAD_PARAMS") == 0);
    cJSON_Delete(p);

    p = cJSON_CreateObject();
    cJSON_AddBoolToObject(p, "angle_rad", 1);
    TEST_ASSERT(strcmp(luna_protocol_handle("set_angle", p, 20000ULL, &data), "COMM_BAD_PARAMS") == 0);
    cJSON_Delete(p);

    p = cJSON_CreateObject();
    cJSON_AddNullToObject(p, "angle_rad");
    TEST_ASSERT(strcmp(luna_protocol_handle("set_angle", p, 20000ULL, &data), "COMM_BAD_PARAMS") == 0);
    cJSON_Delete(p);

    /* Non-finite (NaN / Inf) -> COMM_BAD_PARAMS. */
    p = cJSON_CreateObject();
    cJSON_AddNumberToObject(p, "angle_rad", test_make_nan());
    TEST_ASSERT(strcmp(luna_protocol_handle("set_angle", p, 20000ULL, &data), "COMM_BAD_PARAMS") == 0);
    cJSON_Delete(p);

    p = cJSON_CreateObject();
    cJSON_AddNumberToObject(p, "angle_rad", test_make_inf());
    TEST_ASSERT(strcmp(luna_protocol_handle("set_angle", p, 20000ULL, &data), "COMM_BAD_PARAMS") == 0);
    cJSON_Delete(p);

    /* Out of bounds (> +max_arc_rad/2 or < -max_arc_rad/2) -> COMM_BAD_PARAMS. */
    float lo = 0.0f;
    float hi = 0.0f;
    TEST_ASSERT(luna_service_get_angle_limits(&lo, &hi) == 1);

    p = cJSON_CreateObject();
    cJSON_AddNumberToObject(p, "angle_rad", (double)hi + 0.001);
    TEST_ASSERT(strcmp(luna_protocol_handle("set_angle", p, 20000ULL, &data), "COMM_BAD_PARAMS") == 0);
    cJSON_Delete(p);

    p = cJSON_CreateObject();
    cJSON_AddNumberToObject(p, "angle_rad", (double)lo - 0.001);
    TEST_ASSERT(strcmp(luna_protocol_handle("set_angle", p, 20000ULL, &data), "COMM_BAD_PARAMS") == 0);
    cJSON_Delete(p);

    /* Sweep must still be active after all rejected set_angle attempts. */
    LunaSnapshot snap;
    luna_service_get_snapshot(&snap);
    TEST_ASSERT(snap.sweeping == 1);

    /* Exact +hi boundary succeeds and stops sweep. */
    p = cJSON_CreateObject();
    cJSON_AddNumberToObject(p, "angle_rad", (double)hi);
    TEST_ASSERT(luna_protocol_handle("set_angle", p, 30000ULL, &data) == NULL);
    TEST_ASSERT(cJSON_IsFalse(cJSON_GetObjectItemCaseSensitive(data, "sweeping")));
    TEST_ASSERT(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(data, "points_xy_m")) == 0);
    cJSON_Delete(data);
    data = NULL;
    cJSON_Delete(p);

    /* Exact -lo boundary succeeds. */
    p = cJSON_CreateObject();
    cJSON_AddNumberToObject(p, "angle_rad", (double)lo);
    TEST_ASSERT(luna_protocol_handle("set_angle", p, 40000ULL, &data) == NULL);
    cJSON_Delete(data);
    data = NULL;
    cJSON_Delete(p);

    /* PWM write failure -> LUNA_HW_ERROR; immediate retry after recovery -> succeeds with non-HW_ERROR status! */
    mock_servo_set_pwm_fail(1);
    p = cJSON_CreateObject();
    cJSON_AddNumberToObject(p, "angle_rad", 0.25);
    TEST_ASSERT(strcmp(luna_protocol_handle("set_angle", p, 50000ULL, &data), "LUNA_HW_ERROR") == 0);
    TEST_ASSERT(data == NULL);

    mock_servo_set_pwm_fail(0);
    TEST_ASSERT(luna_protocol_handle("set_angle", p, 60000ULL, &data) == NULL);
    TEST_ASSERT(data != NULL);
    TEST_ASSERT(!assert_str_field(data, "status", "HW_ERROR"));
    TEST_ASSERT(!assert_str_field(data, "quality", "READ_ERROR"));
    cJSON_Delete(data);
    data = NULL;
    cJSON_Delete(p);

    /* stop_sweep succeeds and homes servo. */
    TEST_ASSERT(luna_protocol_handle("stop_sweep", empty, 70000ULL, &data) == NULL);
    TEST_ASSERT(mock_servo_last_pwm_us() == 1500U);
    TEST_ASSERT(cJSON_IsFalse(cJSON_GetObjectItemCaseSensitive(data, "sweeping")));
    cJSON_Delete(data);
    data = NULL;

    cJSON_Delete(empty);
    TEST_ASSERT(host_cjson_live_allocs() == 0);
    return true;
}

static bool test_protocol_oom_lossless_and_leak_free(void)
{
    mock_luna_hw_reset();
    host_cjson_reset_stats();

    LunaSettings s = test_make_valid_settings();
    s.min_point_interval_us = 0ULL;
    TEST_ASSERT(luna_service_initialize(&s) == 1);

    LocomotionStatus walk = test_make_walking(0.15, true);
    ImuSnapshot imu = test_make_imu(0.0, 0.0, 500000ULL);
    mock_uart_push_packet(100U, 900U, 0);
    mock_uart_push_packet(150U, 900U, 0);
    mock_uart_push_packet(200U, 900U, 0);
    luna_service_update(&imu, &walk, 500000ULL);

    cJSON *empty = cJSON_CreateObject();
    int baseline_allocs = host_cjson_live_allocs();
    TEST_ASSERT(baseline_allocs > 0);

    /* Inject allocation failure at every allocation point from 0 until full encoding succeeds. */
    int succeeded_at = -1;
    for (int fail_at = 0; fail_at < 80; ++fail_at) {
        cJSON *data = NULL;
        host_cjson_set_fail_after(fail_at);
        const char *err = luna_protocol_handle("get_snapshot", empty, 501000ULL, &data);
        host_cjson_set_fail_after(-1);

        if (err != NULL) {
            TEST_ASSERT(strcmp(err, "COMM_REPLY_ENCODING_FAILED") == 0);
            TEST_ASSERT(data == NULL);
            /* Zero cJSON allocations leaked on error path! */
            TEST_ASSERT(host_cjson_live_allocs() == baseline_allocs);
            /* All 3 obstacle points MUST still be buffered (not drained on encoding failure)! */
            LunaSnapshot check;
            luna_service_get_snapshot(&check);
            TEST_ASSERT(check.point_count == 3U);
        } else {
            TEST_ASSERT(data != NULL);
            TEST_ASSERT(cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(data, "points_xy_m")) == 3);
            cJSON_Delete(data);
            TEST_ASSERT(host_cjson_live_allocs() == baseline_allocs);
            /* Points drained only once encoding succeeded. */
            LunaSnapshot check;
            luna_service_get_snapshot(&check);
            TEST_ASSERT(check.point_count == 0U);
            succeeded_at = fail_at;
            break;
        }
    }
    TEST_ASSERT(succeeded_at > 0);

    cJSON_Delete(empty);
    TEST_ASSERT(host_cjson_live_allocs() == 0);
    return true;
}

void emit_luna_protocol_wire_samples(void)
{
    char buf[4096];
    mock_luna_hw_reset();
    host_cjson_reset_stats();

    LunaSettings s = test_make_valid_settings();
    s.min_point_interval_us = 0ULL;
    (void)luna_service_initialize(&s);
    cJSON *empty = cJSON_CreateObject();
    cJSON *data = NULL;
    LocomotionStatus walk = test_make_walking(0.15, true);

    /* Sample 1: NO_SIGNAL */
    ImuSnapshot imu = test_make_imu(0.0, 0.0, 100000ULL);
    luna_service_update(&imu, &walk, 100000ULL);
    if (luna_protocol_handle("get_snapshot", empty, 105000ULL, &data) == NULL &&
        host_cjson_serialize(data, buf, sizeof(buf))) {
        printf("SAMPLE_NO_SIGNAL=%s\n", buf);
    }
    cJSON_Delete(data);
    data = NULL;

    /* Sample 2: VALID with 2 obstacle points */
    imu = test_make_imu(0.0, 0.0, 200000ULL);
    mock_uart_push_packet(100U, 1000U, 0);
    mock_uart_push_packet(180U, 1000U, 0);
    luna_service_update(&imu, &walk, 200000ULL);
    if (luna_protocol_handle("get_snapshot", empty, 205000ULL, &data) == NULL &&
        host_cjson_serialize(data, buf, sizeof(buf))) {
        printf("SAMPLE_VALID_POINTS=%s\n", buf);
    }
    cJSON_Delete(data);
    data = NULL;

    /* Sample 3: VALID empty open-space */
    imu = test_make_imu(0.0, 0.0, 300000ULL);
    mock_uart_push_packet(0U, 0U, 0);
    luna_service_update(&imu, &walk, 300000ULL);
    if (luna_protocol_handle("get_snapshot", empty, 304000ULL, &data) == NULL &&
        host_cjson_serialize(data, buf, sizeof(buf))) {
        printf("SAMPLE_VALID_OPEN_SPACE=%s\n", buf);
    }
    cJSON_Delete(data);
    data = NULL;

    /* Sample 4: HW_ERROR (ADC fault) */
    mock_servo_set_pot_fail(1);
    imu = test_make_imu(0.0, 0.0, 310000ULL);
    luna_service_update(&imu, &walk, 310000ULL);
    if (luna_protocol_handle("get_snapshot", empty, 312000ULL, &data) == NULL &&
        host_cjson_serialize(data, buf, sizeof(buf))) {
        printf("SAMPLE_HW_ERROR=%s\n", buf);
    }
    cJSON_Delete(data);
    data = NULL;

    cJSON_Delete(empty);
}

static bool test_protocol_json_rounding_and_negative_zero(void)
{
    mock_luna_hw_reset();
    host_cjson_reset_stats();

    /* Configure mount_y_m = -0.0004f so raw y_m rounds to -0.0 before normalization. */
    LunaSettings s = test_make_valid_settings();
    s.mount_y_m = -0.0004f;
    s.min_point_interval_us = 0ULL;
    TEST_ASSERT(luna_service_initialize(&s) == 1);

    cJSON *empty = cJSON_CreateObject();
    cJSON *data = NULL;
    LocomotionStatus walk = test_make_walking(0.15, true);
    char wire[1024];

    /* 1. Tiny negative servo_angle_rad (-0.00004 rad) & tiny negative y_m (-0.0004 m) -> +0.0 (no "-0"). */
    float tiny_neg_angle = -0.00004f;
    mock_servo_set_pot_v(s.home_v + (tiny_neg_angle / s.rad_per_v));
    ImuSnapshot imu = test_make_imu(0.0, 0.0, 100000ULL);
    mock_uart_push_packet(100U, 1000U, 0);
    luna_service_update(&imu, &walk, 100000ULL);

    TEST_ASSERT(luna_protocol_handle("get_snapshot", empty, 101000ULL, &data) == NULL);
    const cJSON *ang_item = cJSON_GetObjectItemCaseSensitive(data, "servo_angle_rad");
    TEST_ASSERT(cJSON_IsNumber(ang_item));
    TEST_ASSERT(ang_item->valuedouble == 0.0);
    TEST_ASSERT(!signbit(ang_item->valuedouble));

    const cJSON *pts = cJSON_GetObjectItemCaseSensitive(data, "points_xy_m");
    TEST_ASSERT(cJSON_GetArraySize(pts) == 1);
    const cJSON *pt0 = cJSON_GetArrayItem(pts, 0);
    double x0 = cJSON_GetArrayItem(pt0, 0)->valuedouble;
    double y0 = cJSON_GetArrayItem(pt0, 1)->valuedouble;
    TEST_ASSERT_NEAR(x0, 1.229, 1e-12);
    TEST_ASSERT(y0 == 0.0);
    TEST_ASSERT(!signbit(y0));

    TEST_ASSERT(host_cjson_serialize(data, wire, sizeof(wire)) == 1);
    TEST_ASSERT(strstr(wire, "-0") == NULL);
    TEST_ASSERT(strstr(wire, "\"points_xy_m\":[[1.229,0]]") != NULL);
    cJSON_Delete(data);
    data = NULL;

    /* 2. Fractional servo_angle_rad (0.123456 rad) rounds to 4 decimals (0.1235),
     *    and projected point coordinates round to 1 mm (3 decimals).
     */
    float frac_angle = 0.123456f;
    mock_servo_set_pot_v(s.home_v + (frac_angle / s.rad_per_v));
    imu = test_make_imu(0.0, 0.0, 110000ULL);
    mock_uart_push_packet(123U, 1000U, 0);
    luna_service_update(&imu, &walk, 110000ULL);

    TEST_ASSERT(luna_protocol_handle("get_snapshot", empty, 111000ULL, &data) == NULL);
    ang_item = cJSON_GetObjectItemCaseSensitive(data, "servo_angle_rad");
    TEST_ASSERT(cJSON_IsNumber(ang_item));
    TEST_ASSERT_NEAR(ang_item->valuedouble, 0.1235, 1e-12);

    pts = cJSON_GetObjectItemCaseSensitive(data, "points_xy_m");
    TEST_ASSERT(cJSON_GetArraySize(pts) == 1);
    pt0 = cJSON_GetArrayItem(pts, 0);
    x0 = cJSON_GetArrayItem(pt0, 0)->valuedouble;
    y0 = cJSON_GetArrayItem(pt0, 1)->valuedouble;
    TEST_ASSERT_NEAR(x0 * 1000.0, round(x0 * 1000.0), 1e-9);
    TEST_ASSERT_NEAR(y0 * 1000.0, round(y0 * 1000.0), 1e-9);
    cJSON_Delete(data);
    data = NULL;

    /* 3. ADC fault still serializes servo_angle_rad as JSON null. */
    mock_servo_set_pot_fail(1);
    imu = test_make_imu(0.0, 0.0, 120000ULL);
    luna_service_update(&imu, &walk, 120000ULL);
    TEST_ASSERT(luna_protocol_handle("get_snapshot", empty, 121000ULL, &data) == NULL);
    TEST_ASSERT(cJSON_IsNull(cJSON_GetObjectItemCaseSensitive(data, "servo_angle_rad")));
    TEST_ASSERT(host_cjson_serialize(data, wire, sizeof(wire)) == 1);
    TEST_ASSERT(strstr(wire, "\"servo_angle_rad\":null") != NULL);
    cJSON_Delete(data);
    data = NULL;

    cJSON_Delete(empty);
    TEST_ASSERT(host_cjson_live_allocs() == 0);
    return true;
}

void run_luna_protocol_tests(void)
{
    RUN_TEST(test_protocol_envelope_and_uninitialized);
    RUN_TEST(test_protocol_get_snapshot_draining_and_open_space);
    RUN_TEST(test_protocol_set_angle_validation_and_recovery);
    RUN_TEST(test_protocol_oom_lossless_and_leak_free);
    RUN_TEST(test_protocol_json_rounding_and_negative_zero);
}
