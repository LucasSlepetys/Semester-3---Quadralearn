/*
 * AI VALIDATION ONLY: isolated mapping and mock-ADC integration checks.
 * Synthetic examples check signs, units, inverse conversion and failure handling.
 * Installed-data checks connect the real tables, HOME/OTHER and CAD references.
 * No serial port, upload or movement; physical agreement is checked later with FK.
 */
#include "joint_mapping.h"
#include "servo_configuration.h"
#include "installed_endpoints.h"
#include "robot_geometry.h"
#include "servo_feedback.h"
#include "hardware_settings.h"
#include "internal/feedback_adc.h"
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double PI = 3.14159265358979323846;
static int checks;
static const char *group;
static void check(int ok, const char *why)
{
    checks++;
    if (!ok) { fprintf(stderr, "FAIL [%s]: %s\n", group, why); exit(1); }
}
static int near(double a, double b) { return isfinite(a) && fabs(a - b) < 1e-9; }
static double radians(double deg) { return deg * PI / 180.0; }

//Fake ADC labels 100..111 only; no physical GPIO is accessed.
static double voltage[12];
static int fail_read[12], reads;
static uint64_t sample_time;
void feedback_adc_reset(void) { reads = 0; }
FeedbackProblem feedback_adc_configure(int pin, const FeedbackSettings *)
{
    return pin >= 100 && pin < 112 ? FEEDBACK_PROBLEM_NONE : FEEDBACK_PROBLEM_INVALID_PIN;
}
int feedback_adc_read(int pin, double *V, uint64_t *at_us)
{
    reads++;
    if (fail_read[pin - 100]) return 0;
    *V = voltage[pin - 100]; *at_us = sample_time;
    return 1;
}

static void test_known_equations(void)
{
    group = "known equations";
    JointMapping mapping;
    //Moving a from 100 to 90 deg means +20 CAD deg; q moves -20 deg.
    check(joint_mapping_initialize(&mapping, 100, 40, radians(30), radians(-10),
        1, -1, 2) == JOINT_MAPPING_OK, "valid nonzero HOME and non-unit ratio");
    double q = 0, a = 0;
    check(joint_angle_from_servo(&mapping, 90, &q) == JOINT_MAPPING_OK
        && near(q, radians(-30)), "a=90 gives c=50 deg, q=-30 deg");
    check(servo_angle_from_joint(&mapping, radians(-30), &a) == JOINT_MAPPING_OK
        && near(a, 90), "inverse independently recovers a=90 deg");
    double low, high;
    check(joint_limits_from_servo_limits(&mapping, 50, 95, &low, &high) == JOINT_MAPPING_OK
        && near(low, radians(-110)) && near(high, radians(-20)), "converted bounds use radians");

    //All physical/CAD/model directions must work, including a decreasing q(a).
    for (int s_a = -1; s_a <= 1; s_a += 2)
    for (int s_c = -1; s_c <= 1; s_c += 2)
    for (int s_q = -1; s_q <= 1; s_q += 2) {
        check(joint_mapping_initialize(&mapping, 80, 80 + s_a * 60, .3, -.4,
            s_c, s_q, 1.5) == JOINT_MAPPING_OK, "all direction combinations initialize");
        check(joint_angle_from_servo(&mapping, 80, &q) == JOINT_MAPPING_OK
            && near(q, -.4), "HOME always maps to q_0");
        check(joint_angle_from_servo(&mapping, 80 + s_a * 10, &q) == JOINT_MAPPING_OK
            && near(q, -.4 + s_q * radians(15)), "away movement follows s_q, with ratio applied once");
        check(servo_angle_from_joint(&mapping, -.4 + s_q * radians(15), &a) == JOINT_MAPPING_OK
            && near(a, 80 + s_a * 10), "inverse uses sigma=s_q*s_a");
        check(joint_limits_from_servo_limits(&mapping, 60, 100, &low, &high) == JOINT_MAPPING_OK
            && near(low, -.4 - radians(30)) && near(high, -.4 + radians(30)),
            "q limits are sorted even when the mapping decreases");
    }
    puts("PASS: equations, units, all directions and inverse mapping.");
}

static void test_failures(void)
{
    group = "invalid data";
    JointMapping m = {};
    double q = 123, a = 456, low = 12, high = 34;
    check(!joint_mapping_is_available(NULL) && !joint_mapping_is_available(&m), "unknown mapping is unavailable");
    check(joint_angle_from_servo(&m, 50, &q) == JOINT_MAPPING_UNAVAILABLE && q == 123,
        "no invented q from missing mapping");
    check(servo_angle_from_joint(&m, 1, &a) == JOINT_MAPPING_UNAVAILABLE && a == 456,
        "no invented servo target from missing mapping");
    check(joint_mapping_initialize(NULL, 50, 100, 0, 0, 1, 1, 1) == JOINT_MAPPING_INVALID_INPUT,
        "missing output cannot initialize");
    const double invalid_values[] = {NAN, INFINITY, -INFINITY};
    for (unsigned int i = 0; i < sizeof(invalid_values) / sizeof(invalid_values[0]); i++) {
        double bad = invalid_values[i];
        check(joint_mapping_initialize(&m, bad, 100, 0, 0, 1, 1, 1) == JOINT_MAPPING_INVALID_INPUT, "invalid HOME rejected");
        check(joint_mapping_initialize(&m, 50, bad, 0, 0, 1, 1, 1) == JOINT_MAPPING_INVALID_INPUT, "invalid OTHER rejected");
        check(joint_mapping_initialize(&m, 50, 100, bad, 0, 1, 1, 1) == JOINT_MAPPING_INVALID_INPUT, "invalid CAD HOME rejected");
        check(joint_mapping_initialize(&m, 50, 100, 0, bad, 1, 1, 1) == JOINT_MAPPING_INVALID_INPUT, "invalid model HOME rejected");
        check(joint_mapping_initialize(&m, 50, 100, 0, 0, 1, 1, bad) == JOINT_MAPPING_INVALID_INPUT, "invalid ratio rejected");
    }
    check(joint_mapping_initialize(&m, 50, 50, 0, 0, 1, 1, 1) == JOINT_MAPPING_INVALID_INPUT, "equal endpoints have no direction");
    check(joint_mapping_initialize(&m, 50, 100, 0, 0, 0, 1, 1) == JOINT_MAPPING_INVALID_INPUT, "unknown CAD direction rejected");
    check(joint_mapping_initialize(&m, 50, 100, 0, 0, 1, 2, 1) == JOINT_MAPPING_INVALID_INPUT, "direction must be +1 or -1");
    check(joint_mapping_initialize(&m, 50, 100, 0, 0, 1, 1, 0) == JOINT_MAPPING_INVALID_INPUT, "zero ratio rejected");
    check(joint_mapping_initialize(&m, 50, 100, 0, 0, 1, 1, -1) == JOINT_MAPPING_INVALID_INPUT
        && !joint_mapping_is_available(&m), "failed initialize leaves no stale usable mapping");
    joint_mapping_initialize(&m, 50, 100, 0, 0, 1, 1, 1);
    check(joint_angle_from_servo(&m, NAN, &q) == JOINT_MAPPING_INVALID_INPUT && q == 123, "invalid input preserves q");
    check(servo_angle_from_joint(&m, INFINITY, &a) == JOINT_MAPPING_INVALID_INPUT && a == 456, "invalid input preserves a");
    check(joint_angle_from_servo(&m, 60, NULL) == JOINT_MAPPING_INVALID_INPUT, "null q output rejected");
    check(servo_angle_from_joint(&m, 1, NULL) == JOINT_MAPPING_INVALID_INPUT, "null a output rejected");
    check(joint_limits_from_servo_limits(&m, 70, 60, &low, &high) == JOINT_MAPPING_INVALID_INPUT
        && low == 12 && high == 34, "reversed interval does not overwrite limits");
    check(joint_limits_from_servo_limits(&m, 60, 60, &low, &high) == JOINT_MAPPING_INVALID_INPUT, "zero-width command interval rejected");
    check(joint_limits_from_servo_limits(&m, 60, 70, &low, &low) == JOINT_MAPPING_INVALID_INPUT, "limits need distinct outputs");
    m.servo_to_cad_ratio = DBL_MAX;
    check(joint_angle_from_servo(&m, 200, &q) == JOINT_MAPPING_CONVERSION_FAILED && q == 123, "overflow cannot publish a valid angle");
    m.servo_to_cad_ratio = DBL_MIN;
    check(servo_angle_from_joint(&m, 20, &a) == JOINT_MAPPING_CONVERSION_FAILED && a == 456, "inverse overflow cannot publish a target");
    puts("PASS: invalid inputs preserve outputs and never become valid zero angles.");
}

static ServoConfiguration installed;
static void test_installed_data(void)
{
    group = "installed robot data";
    check(servo_configuration_prepare(NULL) == 0, "missing application storage is handled");
    check(servo_configuration_prepare(&installed) == LEG_COUNT * JOINT_COUNT, "all twelve recorded mappings prepare");
    const char *ids[4][3] = {{"S13","S14","S03"},{"S04","S05","S06"},
                            {"S07","S08","S09"},{"S10","S11","S12"}};
    const int away[4][3] = {{-1,-1,1},{1,1,-1},{-1,-1,1},{1,1,-1}};
    for (int l = 0; l < LEG_COUNT; l++) for (int j = 0; j < JOINT_COUNT; j++) {
        const ServoJointConfiguration *servo = &installed.joint[l][j];
        const JointCadReference *cad = &ROBOT_GEOMETRY.joint[l][j];
        const InstalledJointEndpoints *end = &ROBOT_INSTALLED_ENDPOINTS[l][j];
        const ServoJointClearance *gap = &ROBOT_JOINT_CLEARANCES[l][j];
        const ServoJointLimits *limits = &servo->limits;
        double a_0, a_other, q, a;
        check(strcmp(servo->servo_id, ids[l][j]) == 0 && strcmp(end->servo_id, ids[l][j]) == 0, "correct table/endpoints for each joint");
        check(servo->feedback.points == ROBOT_SERVO_CONFIGURATION.joint[l][j].feedback.points, "calibration table is shared, not copied");
        check(servo_angle_from_feedback(&servo->feedback, end->home.voltage_V, &a_0)
            && servo_angle_from_feedback(&servo->feedback, end->other.voltage_V, &a_other), "both captured voltages lie in their servo table");
        check(servo->mapping.servo_away_sign == away[l][j], "direction inferred from the physical endpoints");
        check(joint_angle_from_servo(&servo->mapping, a_0, &q) == JOINT_MAPPING_OK
            && near(q, cad->model_home_rad), "captured HOME produces the CAD mathematical HOME");
        double expected_other = cad->model_home_rad + cad->model_away_sign
            * cad->servo_to_cad_ratio * radians(fabs(a_other - a_0));
        check(joint_angle_from_servo(&servo->mapping, a_other, &q) == JOINT_MAPPING_OK
            && near(q, expected_other), "OTHER has the correct model direction and travel");
        check(servo_angle_from_joint(&servo->mapping, expected_other, &a) == JOINT_MAPPING_OK
            && near(a, a_other), "reverse conversion reaches the measured OTHER angle");
        double a_H = a_0 + away[l][j] * gap->home_deg;
        double a_O = a_other - away[l][j] * gap->other_deg;
        check(limits->available && near(limits->servo_min_deg, fmin(a_H,a_O))
            && near(limits->servo_max_deg, fmax(a_H,a_O)), "HOME/OTHER clearances are applied inward, then sorted");
        double q_H = cad->model_home_rad + cad->model_away_sign * cad->servo_to_cad_ratio * radians(gap->home_deg);
        double q_O = expected_other - cad->model_away_sign * cad->servo_to_cad_ratio * radians(gap->other_deg);
        check(near(limits->joint_min_rad, fmin(q_H,q_O)) && near(limits->joint_max_rad, fmax(q_H,q_O)),
            "mathematical limits describe the same cleared physical interval");
        joint_angle_from_servo(&servo->mapping, a_0, &q);
        check(q < limits->joint_min_rad || q > limits->joint_max_rad, "measured HOME is reported, not clamped inside clearances");
        check(!joint_mapping_is_available(&ROBOT_SERVO_CONFIGURATION.joint[l][j].mapping), "startup does not mutate the source constants");
        printf("  %s: mapping and cleared limits ready.\n", servo->servo_id);
    }
    puts("PASS: all twelve installed mappings and command intervals.");
}

static void sweep(uint64_t now)
{
    for (int i = 0; i < 12; i++) {
        int before = reads;
        servo_feedback_update(now);
        check(reads == before + 1, "mapping adds no extra ADC reads or waiting loop");
    }
}

static void test_feedback_integration(void)
{
    group = "real Feedback with fake ADC";
    FeedbackSettings settings = ROBOT_FEEDBACK_SETTINGS;
    for (int l = 0; l < 4; l++) for (int j = 0; j < 3; j++) {
        settings.gpio[l][j] = 100 + l * 3 + j;
        voltage[l * 3 + j] = ROBOT_INSTALLED_ENDPOINTS[l][j].home.voltage_V;
    }
    check(servo_feedback_initialize(&settings, &installed) == FEEDBACK_READY, "prepared configuration makes all mappings available");
    JointFeedbackSnapshot q;
    FeedbackDiagnosticSnapshot d;
    for (unsigned int n = 0; n < settings.average_count; n++) {
        sample_time = 1000 + n * settings.sample_period_us;
        sweep(1 + n * settings.sample_period_us);
        servo_feedback_get_snapshot(&q);
        if (n + 1 < settings.average_count)
            check(q.joint[0][0].quality == MEASUREMENT_UNAVAILABLE, "q still waits for the full averaging window");
    }
    servo_feedback_get_diagnostics(&d);
    uint64_t centre = 1000 + (settings.average_count - 1) * settings.sample_period_us / 2;
    for (int l = 0; l < 4; l++) for (int j = 0; j < 3; j++) {
        check(q.joint[l][j].quality == MEASUREMENT_VALID
            && near(q.joint[l][j].value_rad, ROBOT_GEOMETRY.joint[l][j].model_home_rad), "live V -> a -> q uses the installed mapping");
        check(q.joint[l][j].sampled_at_us == centre && d.joint[l][j].servo_angle_at_us == centre,
            "q keeps the averaging-window timestamp of its input a");
        check(d.joint[l][j].servo_angle_quality == MEASUREMENT_VALID
            && d.joint[l][j].problem == FEEDBACK_PROBLEM_NONE, "V/a diagnostics remain available to calibration");
    }
    double previous_q = q.joint[0][0].value_rad;
    fail_read[0] = 1;
    sample_time += settings.sample_period_us;
    sweep(sample_time);
    servo_feedback_get_snapshot(&q);
    check(q.joint[0][0].quality == MEASUREMENT_READ_ERROR
        && q.joint[0][0].value_rad == previous_q && q.joint[0][0].sampled_at_us == centre,
        "failed ADC preserves the last q/time and marks it invalid");
    check(q.joint[3][2].quality == MEASUREMENT_VALID, "one failed joint does not block the rest");
    fail_read[0] = 0;
    for (unsigned int n = 0; n < settings.average_count; n++) {
        voltage[0] = ROBOT_INSTALLED_ENDPOINTS[0][0].other.voltage_V;
        sample_time += settings.sample_period_us;
        sweep(sample_time);
        servo_feedback_get_snapshot(&q);
        if (n + 1 < settings.average_count)
            check(q.joint[0][0].quality == MEASUREMENT_UNAVAILABLE, "recovery requires a fresh full window");
    }
    check(q.joint[0][0].quality == MEASUREMENT_VALID, "valid q returns after recovery");
    JointFeedbackSnapshot copy = q;
    q.joint[0][0].value_rad = 999;
    servo_feedback_get_snapshot(&q);
    check(q.joint[0][0].value_rad == copy.joint[0][0].value_rad, "consumers receive a copy, not private Feedback storage");

    //A prepared mapping remains readable even with command limits unavailable.
    installed.joint[0][0].limits.available = 0;
    settings.average_count = 1;
    servo_feedback_initialize(&settings, &installed);
    sample_time += settings.sample_period_us; sweep(sample_time);
    servo_feedback_get_snapshot(&q);
    check(q.joint[0][0].quality == MEASUREMENT_VALID, "command-limit availability does not gate measurement");

    //Deliberate conversion overflow: a stays valid, q must retain its old value/time.
    installed.joint[0][0].mapping.servo_to_cad_ratio = DBL_MAX;
    servo_feedback_initialize(&settings, &installed);
    voltage[0] = ROBOT_INSTALLED_ENDPOINTS[0][0].home.voltage_V;
    sample_time += settings.sample_period_us; sweep(sample_time);
    servo_feedback_get_snapshot(&copy);
    voltage[0] = installed.joint[0][0].feedback.points[0].feedback_V; //a=0; overflows this fake ratio.
    sample_time += settings.sample_period_us; sweep(sample_time);
    servo_feedback_get_snapshot(&q); servo_feedback_get_diagnostics(&d);
    check(q.joint[0][0].quality == MEASUREMENT_CONVERSION_ERROR
        && q.joint[0][0].value_rad == copy.joint[0][0].value_rad
        && q.joint[0][0].sampled_at_us == copy.joint[0][0].sampled_at_us,
        "conversion failure preserves the previous mathematical measurement");
    check(d.joint[0][0].servo_angle_quality == MEASUREMENT_VALID, "mapping failure does not invalidate a valid physical angle");
    puts("PASS: Feedback warm-up, shared snapshots, timestamps and failure recovery.");
}

int main(void)
{
    test_known_equations();
    test_failures();
    test_installed_data();
    test_feedback_integration();
    printf("AI HOST PASS: %d checks. No hardware, PWM or physical FK agreement tested.\n", checks);
    return 0;
}
