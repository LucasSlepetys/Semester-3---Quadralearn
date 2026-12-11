/*
 * AI VALIDATION ONLY: desktop checks with synthetic voltages and a fake ADC.
 * This file never accesses a robot. It can be deleted with this test folder.
 * Real mapped q paths are checked separately in ai_joint_mapping_test.cpp.
 * Passing proves software behaviour, not physical pins, calibration or CAD mapping.
 */
#include "servo_feedback.h"
#include "hardware_settings.h"
#include "internal/feedback_adc.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int checks;
static int reads;
static int configurations;
static int order[128];
static double mock_voltage[12];
static uint64_t mock_time;
static int read_failure[12];
static FeedbackProblem setup_failure[12];

static void check(int condition, const char *description)
{
    checks++;
    if (!condition) {
        printf("FAIL: %s\n", description);
        exit(1);
    }
}

static int near(double actual, double expected)
{
    return fabs(actual - expected) < 1e-10;
}

//Only test GPIO labels 100..111; these are not ESP32 pin assignments.
void feedback_adc_reset(void) { reads = configurations = 0; }
FeedbackProblem feedback_adc_configure(int pin, const FeedbackSettings *)
{
    configurations++;
    if (pin < 100 || pin > 111) return FEEDBACK_PROBLEM_INVALID_PIN;
    return setup_failure[pin - 100];
}
int feedback_adc_read(int pin, double *V, uint64_t *at_us)
{
    int channel = pin - 100;
    order[reads % 128] = channel;
    reads++;
    if (read_failure[channel]) return 0;
    *V = mock_voltage[channel];
    *at_us = mock_time;
    return 1;
}


static const ServoCalibrationPoint example_table[] = {{0, 0, NAN}, {40, 2, NAN}, {80, 4, NAN}};
static FeedbackSettings settings;
static ServoConfiguration servos;
static JointFeedbackSnapshot q;
static FeedbackDiagnosticSnapshot d;

static void arrange(unsigned int N, int channels)
{
    memset(&settings, 0, sizeof(settings));
    memset(&servos, 0, sizeof(servos));
    memset(read_failure, 0, sizeof(read_failure));
    memset(setup_failure, 0, sizeof(setup_failure));
    for (int i = 0; i < 12; i++) {
        settings.gpio[i / 3][i % 3] = i < channels ? 100 + i : FEEDBACK_GPIO_UNCONFIGURED;
        servos.joint[i / 3][i % 3].feedback.points = example_table;
        servos.joint[i / 3][i % 3].feedback.point_count = 3;
        mock_voltage[i] = 2;
    }
    settings.adc_resolution_bits = 12;
    settings.adc_attenuation = FEEDBACK_ADC_ATTENUATION_12_DB;
    settings.sample_period_us = 100;
    settings.average_count = N;
    mock_time = 1000;
}

static void snapshots(void)
{
    servo_feedback_get_snapshot(&q);
    servo_feedback_get_diagnostics(&d);
}

static void sample(uint64_t now, uint64_t actual_time, double V)
{
    mock_voltage[0] = V;
    mock_time = actual_time;
    int previous = reads;
    servo_feedback_update(now);
    check(reads == previous + 1, "A due update must perform exactly one ADC read");
    snapshots();
}

static void test_configuration(void)
{
    //A deliberately empty fixture must remain unusable as real data is added.
    FeedbackSettings blank_settings = {};
    ServoConfiguration blank_servos = {};
    for (int leg = 0; leg < LEG_COUNT; leg++) for (int joint = 0; joint < JOINT_COUNT; joint++)
        blank_settings.gpio[leg][joint] = FEEDBACK_GPIO_UNCONFIGURED;
    check(servo_feedback_initialize(&blank_settings, &blank_servos) == FEEDBACK_INVALID_SETTINGS,
          "Blank settings must report INVALID_SETTINGS");
    servo_feedback_update(1000000);
    check(reads == 0 && configurations == 0, "Blank settings must not configure or sample GPIOs");
    snapshots();
    for (int leg = 0; leg < LEG_COUNT; leg++) for (int joint = 0; joint < JOINT_COUNT; joint++)
        check(q.joint[leg][joint].quality == MEASUREMENT_UNAVAILABLE, "Unconfigured does not mean a valid zero angle");
    arrange(FEEDBACK_WINDOW_CAPACITY + 1, 1);
    check(servo_feedback_initialize(&settings, &servos) == FEEDBACK_INVALID_SETTINGS, "Reject N beyond fixed storage capacity");
    arrange(1, 1);
    settings.sample_period_us = 0;
    check(servo_feedback_initialize(&settings, &servos) == FEEDBACK_INVALID_SETTINGS, "An unchosen sample period does not start sampling");
    arrange(1, 1);
    settings.adc_attenuation = FEEDBACK_ADC_ATTENUATION_UNCONFIGURED;
    check(servo_feedback_initialize(&settings, &servos) == FEEDBACK_INVALID_SETTINGS, "ADC range must be explicitly configured");
    check(servo_feedback_initialize(NULL, &servos) == FEEDBACK_INVALID_SETTINGS, "Missing settings cannot initialize");
    check(servo_feedback_initialize(&settings, NULL) == FEEDBACK_INVALID_SETTINGS, "Missing configuration pointer cannot initialize");

    arrange(1, 2);
    settings.gpio[0][1] = settings.gpio[0][0];
    check(servo_feedback_initialize(&settings, &servos) == FEEDBACK_PARTIAL, "Duplicate pins are reported as partial configuration");
    snapshots();
    check(d.joint[0][0].setup_problem == FEEDBACK_PROBLEM_DUPLICATE_PIN && d.joint[0][1].setup_problem == FEEDBACK_PROBLEM_DUPLICATE_PIN,
          "Both duplicate assignments must be identified");
    servo_feedback_update(100);
    check(reads == 0, "Duplicate channels must not silently represent two different servos");

    arrange(1, 1);
    setup_failure[0] = FEEDBACK_PROBLEM_ADC_SETUP;
    check(servo_feedback_initialize(&settings, &servos) == FEEDBACK_HARDWARE_SETUP_FAILED, "Failure of all requested ADC channels has a setup result");
    arrange(1, 2);
    setup_failure[0] = FEEDBACK_PROBLEM_ADC_SETUP;
    check(servo_feedback_initialize(&settings, &servos) == FEEDBACK_PARTIAL, "One setup failure must not block a working channel");
    servo_feedback_update(100);
    check(reads == 1 && order[0] == 1, "Other configured channels continue after one setup failure");
}

static void test_window_and_failure(void)
{
    //Irregular acquisition times distinguish the mean time from endpoint midpoint.
    arrange(3, 1);
    check(servo_feedback_initialize(&settings, &servos) == FEEDBACK_PARTIAL, "One-leg/joint setups remain partial but can sample");
    check(reads == 0, "Initialization must not wait for or take readings");
    sample(100, 1000, 1);
    check(d.joint[0][0].voltage_quality == MEASUREMENT_VALID, "Voltage is available during warm-up");
    check(d.joint[0][0].servo_angle_quality == MEASUREMENT_UNAVAILABLE, "Physical angle waits for N samples");
    servo_feedback_update(199);
    check(reads == 1, "Calling update early must not increase the sampling rate");
    sample(200, 1010, 2);
    check(q.joint[0][0].quality == MEASUREMENT_UNAVAILABLE, "Mathematical angle also waits for N samples");
    sample(300, 1040, 3);
    check(near(d.joint[0][0].mean_voltage_V, 2) && near(d.joint[0][0].min_voltage_V, 1) && near(d.joint[0][0].max_voltage_V, 3), "Mean/min/max must describe the same current window");
    check(near(d.joint[0][0].servo_angle_deg, 40), "Mean voltage is interpolated into physical a");
    check(d.joint[0][0].servo_angle_at_us == 1016, "Angle time is floor(mean(actual sample times)), not update time or midpoint");
    check(d.joint[0][0].oldest_sample_at_us == 1000 && d.joint[0][0].newest_sample_at_us == 1040, "Diagnostics preserve the contributing time bounds");
    check(q.joint[0][0].quality == MEASUREMENT_UNAVAILABLE && d.joint[0][0].problem == FEEDBACK_PROBLEM_MAPPING_MISSING,
          "Unprepared mapping stays unavailable while physical a remains valid");
    double output = 7;
    check(joint_angle_from_servo(&servos.joint[0][0].mapping, 40, &output) == JOINT_MAPPING_UNAVAILABLE && output == 7,
          "An unconfigured CAD mapper must never invent a value");
    sample(400, 1100, 4);
    check(near(d.joint[0][0].mean_voltage_V, 3) && near(d.joint[0][0].min_voltage_V, 2) && near(d.joint[0][0].max_voltage_V, 4), "Moving average replaces the oldest sample instead of batching");
    check(d.joint[0][0].servo_angle_at_us == 1050 && near(d.joint[0][0].servo_angle_deg, 60), "Rolling-window angle and centre time update together");

    JointFeedbackSnapshot saved = q;
    FeedbackDiagnosticSnapshot saved_d = d;
    q.joint[0][0].value_rad = 999;
    for (int i = 0; i < 8; i++) snapshots();
    check(reads == 4 && d.joint[0][0].newest_sample_at_us == 1100, "Getters neither acquire nor restamp measurements");
    check(d.joint[0][0].servo_angle_deg == saved_d.joint[0][0].servo_angle_deg, "Getters copy cached values without clearing them");
    read_failure[0] = 1;
    sample(500, 1200, 2);
    check(d.joint[0][0].samples_collected == 0 && d.joint[0][0].problem == FEEDBACK_PROBLEM_ADC_READ, "Read failure empties only the affected averaging window");
    check(q.joint[0][0].quality == MEASUREMENT_READ_ERROR, "Read failure invalidates q immediately");
    check(d.joint[0][0].servo_angle_deg == saved_d.joint[0][0].servo_angle_deg && d.joint[0][0].servo_angle_at_us == saved_d.joint[0][0].servo_angle_at_us,
          "Retained physical angle must keep its own old time");
    read_failure[0] = 0;
    sample(600, 1300, 1);
    sample(700, 1400, 1);
    check(d.joint[0][0].servo_angle_quality == MEASUREMENT_UNAVAILABLE, "Recovery must wait for a fresh full window");
    sample(800, 1500, 1);
    check(d.joint[0][0].servo_angle_quality == MEASUREMENT_VALID && near(d.joint[0][0].mean_voltage_V,1), "Recovery cannot mix samples from before the failure");
    servo_feedback_get_snapshot(NULL);
    servo_feedback_get_diagnostics(NULL);
    check(reads == 8, "Null getters have no acquisition side effects");
    (void)saved;
}

static void test_conversions(void)
{
    //Calibration failures must not erase good voltage data or extrapolate angles.
    arrange(1, 1);
    servos.joint[0][0].feedback.points = NULL;
    servos.joint[0][0].feedback.point_count = 0;
    servo_feedback_initialize(&settings, &servos);
    sample(100,1000,2);
    check(d.joint[0][0].voltage_quality == MEASUREMENT_VALID && d.joint[0][0].problem == FEEDBACK_PROBLEM_CALIBRATION_MISSING,
          "Voltage capture must work without a servo table");
    arrange(1, 1);
    servo_feedback_initialize(&settings, &servos);
    sample(100,1000,2);
    double previous_a=d.joint[0][0].servo_angle_deg;
    sample(200,1100,5);
    check(d.joint[0][0].problem == FEEDBACK_PROBLEM_OUTSIDE_CALIBRATION && d.joint[0][0].voltage_quality == MEASUREMENT_VALID,
          "Out-of-table voltage remains visible and invalidates angle conversion");
    check(d.joint[0][0].servo_angle_deg == previous_a && d.joint[0][0].servo_angle_at_us == 1000, "Conversion failure cannot relabel a retained angle with new time");
    sample(300,1200,0);
    check(d.joint[0][0].servo_angle_quality == MEASUREMENT_VALID && d.joint[0][0].servo_angle_deg == 0, "A successful zero-volt reading is not itself an ADC error");
    sample(400,1300,NAN);
    check(d.joint[0][0].voltage_quality == MEASUREMENT_INVALID_VALUE && d.joint[0][0].samples_collected == 0, "Nonfinite acquisition cannot contaminate the window");

    const ServoCalibrationPoint descending[]={{0,4,NAN},{40,2,NAN},{80,0,NAN}};
    const ServoCalibration reverse={descending,3};
    double a=-1;
    check(servo_angle_from_feedback(&reverse,1,&a) && near(a,60), "Descending voltage tables interpolate correctly");
    check(!servo_angle_from_feedback(&reverse,5,&a) && near(a,60), "Interpolation never extrapolates or overwrites a failed result");
    const ServoCalibrationPoint duplicate[]={{0,1,NAN},{20,1,NAN}};
    const ServoCalibration bad={duplicate,2};
    check(!servo_calibration_is_valid(&bad), "Zero-width interpolation intervals are rejected");
    arrange(1,1);
    servos.joint[0][0].feedback=bad;
    servo_feedback_initialize(&settings,&servos);
    sample(100,1000,1);
    check(d.joint[0][0].problem==FEEDBACK_PROBLEM_CALIBRATION_INVALID, "Malformed calibration is reported without blocking voltage reads");
}

static void test_scheduling_and_timing(void)
{
    arrange(1,12);
    FeedbackInitCode result=servo_feedback_initialize(&settings,&servos);
    check(result==FEEDBACK_PARTIAL,"Unconfigured mapping is visible in the setup result");
    for(int i=0;i<12;i++) {
        servo_feedback_update(1000);
        check(reads==i+1 && order[i]==i,"Round-robin acquisition handles one joint per call fairly");
    }
    servo_feedback_update(1000);
    check(reads==12,"A completed sweep must not resample joints before their period");
    read_failure[0]=1;
    for(int i=0;i<12;i++) servo_feedback_update(1000000);
    check(reads==24,"A delayed application pass must not replay all missed time slots");
    snapshots();
    check(d.joint[0][0].problem==FEEDBACK_PROBLEM_ADC_READ && d.joint[3][2].voltage_quality==MEASUREMENT_VALID,
          "One failed read must not stop acquisition on other legs");
    servo_feedback_update(1000000);
    check(reads==24,"There is no catch-up read burst for any individual joint");

    //Large clock values catch overflow/precision mistakes in the window time mean.
    arrange(3,1);
    servo_feedback_initialize(&settings,&servos);
    sample(100,UINT64_MAX-100,1);
    sample(200,UINT64_MAX-90,1);
    sample(300,UINT64_MAX-60,1);
    check(d.joint[0][0].servo_angle_at_us==UINT64_MAX-84,"Mean timestamp avoids overflowing sums or losing large-clock precision");
    sample(400,UINT64_MAX-120,1);
    check(d.joint[0][0].problem==FEEDBACK_PROBLEM_INVALID_SAMPLE && d.joint[0][0].samples_collected==0,"Backward acquisition timestamps cannot corrupt the window");

    arrange(FEEDBACK_WINDOW_CAPACITY,1);
    servo_feedback_initialize(&settings,&servos);
    for(unsigned int i=0;i<FEEDBACK_WINDOW_CAPACITY+3;i++) sample(100*(i+1),1000+100*i,(double)(i%4));
    check(d.joint[0][0].samples_collected==FEEDBACK_WINDOW_CAPACITY && d.joint[0][0].voltage_quality==MEASUREMENT_VALID,
          "The largest allowed window fills and wraps without exceeding its storage");
}

static void test_installed_configuration(void)
{
    arrange(8, 12); //Clear failures left by earlier synthetic cases.
    //Check the two supplied assignment sheets, including S13/S14 and the corrected pins.
    const char *ids[LEG_COUNT][JOINT_COUNT] = {
        {"S13", "S14", "S03"}, {"S04", "S05", "S06"},
        {"S07", "S08", "S09"}, {"S10", "S11", "S12"}
    };
    const int feedback_pins[LEG_COUNT][JOINT_COUNT] = {
        {4, 5, 6}, {1, 2, 11}, {20, 8, 9}, {17, 19, 12}
    };
    const int pwm_pins[LEG_COUNT][JOINT_COUNT] = {
        {7, 15, 16}, {42, 41, 40}, {18, 3, 46}, {45, 48, 47}
    };
    check(ROBOT_SERVO_CONFIGURATION.pwm_calibration_frequency_hz == 50,
          "PWM percentages belong to the confirmed 50 Hz calibration");
    for (int leg = 0; leg < LEG_COUNT; leg++) for (int joint = 0; joint < JOINT_COUNT; joint++) {
        const ServoJointConfiguration *servo = &ROBOT_SERVO_CONFIGURATION.joint[leg][joint];
        const ServoCalibration *calibration = &servo->feedback;
        check(servo->servo_id != NULL && strcmp(servo->servo_id, ids[leg][joint]) == 0,
              "Installed servo ID matches the new spreadsheet assignment");
        check(ROBOT_FEEDBACK_SETTINGS.gpio[leg][joint] == feedback_pins[leg][joint],
              "Feedback pin includes the user-confirmed rear hip-roll swap");
        check(ROBOT_SERVO_PWM_GPIO[leg][joint] == pwm_pins[leg][joint],
              "Stored PWM pin matches the table; no output is enabled");
        check(servo->mapping.type == JOINT_MAPPING_UNCONFIGURED,
              "Source tables remain unchanged; startup builds mappings separately");
        check(servo_calibration_is_valid(calibration) && calibration->point_count == 19,
              "Each supplied table contains 19 usable feedback calibration rows");
        for (unsigned int i = 0; i < calibration->point_count; i++) {
            const ServoCalibrationPoint *p = &calibration->points[i];
            double a = -999;
            check(near(p->servo_angle_deg, 10.0 * i), "Calibration rows cover the supplied 0..180 degree scan");
            check(isfinite(p->pwm_duty_percent) && p->pwm_duty_percent > 0 && p->pwm_duty_percent < 100,
                  "Imported PWM values are percentages, not pulse durations");
            check(servo_angle_from_feedback(calibration, p->feedback_V, &a) && near(a, p->servo_angle_deg),
                  "Every imported voltage knot recovers its physical servo angle");
            if (i == 0) continue;
            const ServoCalibrationPoint *previous = &calibration->points[i - 1];
            check(p->pwm_duty_percent > previous->pwm_duty_percent, "Measured PWM duties increase along each table");
            double midpoint_V = (previous->feedback_V + p->feedback_V) / 2;
            check(servo_angle_from_feedback(calibration, midpoint_V, &a)
                  && near(a, (previous->servo_angle_deg + p->servo_angle_deg) / 2),
                  "Interpolation works between every pair of imported feedback rows");
        }
        double a = -999;
        check(!servo_angle_from_feedback(calibration, calibration->points[0].feedback_V - 0.001, &a) && a == -999,
              "A voltage below the measured table cannot produce an extrapolated angle");
        check(!servo_angle_from_feedback(calibration, calibration->points[18].feedback_V + 0.001, &a) && a == -999,
              "A voltage above the measured table cannot produce an extrapolated angle");
    }

    //Raw source configuration has no derived mappings until prepare() is called.
    check(ROBOT_FEEDBACK_SETTINGS.adc_resolution_bits == 12 &&
          ROBOT_FEEDBACK_SETTINGS.adc_attenuation == FEEDBACK_ADC_ATTENUATION_12_DB &&
          ROBOT_FEEDBACK_SETTINGS.sample_period_us == 10000 && ROBOT_FEEDBACK_SETTINGS.average_count == 8,
          "Configured acquisition matches the approved starting settings");
    FeedbackSettings bench_settings = ROBOT_FEEDBACK_SETTINGS;
    for (int l = 0; l < 4; l++) for (int j = 0; j < 3; j++) bench_settings.gpio[l][j] = 100 + l * 3 + j;
    FeedbackInitCode initialized = servo_feedback_initialize(&bench_settings, &ROBOT_SERVO_CONFIGURATION);
    check(initialized == FEEDBACK_PARTIAL, "Configured ADC and tables work with an unprepared source configuration");
    check(reads == 0 && configurations == 12, "Initialize configures channels without taking samples");
    servo_feedback_update(1000000);
    check(reads == 1, "One scheduled call takes only one ADC sample");

    //Use the actual tables with a fake ADC: all a values work while real q remains unavailable.
    arrange(3, 12);
    servos = ROBOT_SERVO_CONFIGURATION;
    servo_feedback_initialize(&settings, &servos);
    for (int i = 0; i < 12; i++) mock_voltage[i] = servos.joint[i / 3][i % 3].feedback.points[9].feedback_V;
    for (int sweep = 0; sweep < 3; sweep++) {
        mock_time = 1000 + 100 * sweep;
        for (int i = 0; i < 12; i++) servo_feedback_update(100 + 100 * sweep);
    }
    snapshots();
    for (int leg = 0; leg < LEG_COUNT; leg++) for (int joint = 0; joint < JOINT_COUNT; joint++) {
        check(d.joint[leg][joint].servo_angle_quality == MEASUREMENT_VALID
              && near(d.joint[leg][joint].servo_angle_deg, 90),
              "All twelve actual calibration tables work through the averaging service");
        check(q.joint[leg][joint].quality == MEASUREMENT_UNAVAILABLE
              && d.joint[leg][joint].problem == FEEDBACK_PROBLEM_MAPPING_MISSING,
              "Unprepared mapping stays unavailable after a valid calibrated angle is published");
    }
}

int main(void)
{
    test_configuration();
    test_installed_configuration();
    test_window_and_failure();
    test_conversions();
    test_scheduling_and_timing();
    printf("AI HOST PASS: %d checks (unconfigured mapping and Feedback regression).\n",checks);
    puts("Host-only: imported data and software checked; no hardware, PWM or physical CAD mapping tested.");
    return 0;
}
