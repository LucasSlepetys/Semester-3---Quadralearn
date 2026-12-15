/*
 * Measured servo tables and installed IDs from the supplied spreadsheets.
 * Each row stores physical angle a [deg], filtered feedback [V], and PWM [%].
 * Feedback uses only a and V; PWM data is reserved for the output service.
 * Startup derives mappings and command limits from the saved endpoints and CAD.
 */
#include "servo_configuration.h"
#include "installed_endpoints.h"
#include "robot_geometry.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static const JointMapping UNCONFIGURED_MAPPING = {
    JOINT_MAPPING_UNCONFIGURED, NAN, NAN, NAN, 0, 0, 0, NAN};
static const ServoJointLimits UNCONFIGURED_LIMITS = {0, NAN, NAN, NAN, NAN};

// Temporary S14 defaults. Positive feedback_V subtracts from every table voltage.
// Set to zero after replacing the table with a corrected calibration.
const double TEMP_OFFSET_FEEDBACK_V = 0.0;
// Positive pwm_us lengthens S14 pulses. UI changes last only until restart.
const double TEMP_OFFSET_PWM_US = 200.0;

// Source: Servo_Calibration.xlsm, matching servo sheet, rows 3..21.
// All tables were measured at 50 Hz; this is calibration data, not a PWM command.
static const ServoCalibrationPoint S13_CALIBRATION[] = {
    // a [deg], V [V], duty [%].
    {0.0, 0.095, 1.7},
    {10.0, 0.23, 2.3},
    {20.0, 0.38, 2.9},
    {30.0, 0.53, 3.4},
    {40.0, 0.67, 3.9},
    {50.0, 0.81, 4.4},
    {60.0, 0.97, 5.0},
    {70.0, 1.13, 5.5},
    {80.0, 1.26, 6.0},
    {90.0, 1.44, 6.5},
    {100.0, 1.58, 7.0},
    {110.0, 1.75, 7.6},
    {120.0, 1.89, 8.1},
    {130.0, 2.06, 8.7},
    {140.0, 2.2, 9.2},
    {150.0, 2.37, 9.8},
    {160.0, 2.52, 10.3},
    {170.0, 2.68, 10.8},
    {180.0, 2.84, 11.4},
};

// S14 reaches 3.25 V: verify the installed range against the ADC range.
static const ServoCalibrationPoint S14_CALIBRATION[] = {
    // a [deg], V [V], duty [%].
    {0.0, 0.1735, 1.8},
    {10.0, 0.332, 2.3},
    {20.0, 0.51, 2.9},
    {30.0, 0.68, 3.4},
    {40.0, 0.84, 3.9},
    {50.0, 1.0, 4.4},
    {60.0, 1.185, 5.0},
    {70.0, 1.35, 5.5},
    {80.0, 1.53, 6.1},
    {90.0, 1.715, 6.7},
    {100.0, 1.88, 7.2},
    {110.0, 2.03, 7.7},
    {120.0, 2.225, 8.3},
    {130.0, 2.375, 8.8},
    {140.0, 2.55, 9.4},
    {150.0, 2.765, 9.9},
    {160.0, 2.935, 10.5},
    {170.0, 3.0, 11.0},
    {180.0, 3.25, 11.5},
};

//! this data is from S15 even though its written S03
// static const ServoCalibrationPoint S03_CALIBRATION[] = {
//     //a [deg], V [V], duty [%].
//     {0.0, 0.04, 1.8},
//     {10.0, 0.2, 2.3},
//     {20.0, 0.34, 2.7},
//     {30.0, 0.5, 3.3},
//     {40.0, 0.65, 3.8},
//     {50.0, 0.78, 4.3},
//     {60.0, 0.9, 4.8},
//     {70.0, 1.05, 5.3},
//     {80.0, 1.21, 5.9},
//     {90.0, 1.37, 6.4},
//     {100.0, 1.53, 7.0},
//     {110.0, 1.69, 7.5},
//     {120.0, 1.85, 8.1},
//     {130.0, 2.01, 8.7},
//     {140.0, 2.17, 9.3},
//     {150.0, 2.33, 9.8},
//     {160.0, 2.47, 10.3},
//     {170.0, 2.61, 10.8},
//     {180.0, 2.77, 11.4},
// };

// Servo 03 (S15)
//! this data is from S15 even though its written S03
static const ServoCalibrationPoint S03_CALIBRATION[] = {
    // a [deg], V [V], duty [%].
    {0.0, 0.048, 1.8},
    {10.0, 0.194, 2.3},
    {20.0, 0.340, 2.8},
    {30.0, 0.511, 3.4},
    {40.0, 0.648, 3.9},
    {50.0, 0.788, 4.4},
    {60.0, 0.968, 5.0},
    {70.0, 1.110, 5.5},
    {80.0, 1.281, 6.1},
    {90.0, 1.426, 6.6},
    {100.0, 1.600, 7.2},
    {110.0, 1.739, 7.7},
    {120.0, 1.900, 8.3},
    {130.0, 2.050, 8.8},
    {140.0, 2.220, 9.4},
    {150.0, 2.360, 9.9},
    {160.0, 2.510, 10.4},
    {170.0, 2.660, 10.9},
    {180.0, 2.820, 11.4},
};

static const ServoCalibrationPoint S04_CALIBRATION[] = {
    // a [deg], V [V], duty [%].
    {0.0, 0.05, 1.8},
    {10.0, 0.2, 2.3},
    {20.0, 0.34, 2.9},
    {30.0, 0.48, 3.4},
    {40.0, 0.64, 3.9},
    {50.0, 0.8, 4.4},
    {60.0, 0.93, 5.0},
    {70.0, 1.1, 5.5},
    {80.0, 1.25, 6.0},
    {90.0, 1.41, 6.6},
    {100.0, 1.57, 7.1},
    {110.0, 1.71, 7.6},
    {120.0, 1.86, 8.2},
    {130.0, 2.01, 8.7},
    {140.0, 2.17, 9.2},
    {150.0, 2.3, 9.7},
    {160.0, 2.47, 10.3},
    {170.0, 2.61, 10.8},
    {180.0, 2.77, 11.4},
};

static const ServoCalibrationPoint S05_CALIBRATION[] = {
    // a [deg], V [V], duty [%].
    {0.0, 0.06, 1.8},
    {10.0, 0.19, 2.3},
    {20.0, 0.335, 2.8},
    {30.0, 0.48, 3.4},
    {40.0, 0.65, 4.0},
    {50.0, 0.8, 4.5},
    {60.0, 0.96, 5.1},
    {70.0, 1.13, 5.6},
    {80.0, 1.29, 6.2},
    {90.0, 1.45, 6.7},
    {100.0, 1.59, 7.2},
    {110.0, 1.74, 7.8},
    {120.0, 1.89, 8.2},
    {130.0, 2.03, 8.8},
    {140.0, 2.17, 9.3},
    {150.0, 2.33, 9.8},
    {160.0, 2.49, 10.4},
    {170.0, 2.65, 10.9},
    {180.0, 2.81, 11.5},
};

static const ServoCalibrationPoint S06_CALIBRATION[] = {
    // a [deg], V [V], duty [%].
    {0.0, 0.04, 1.8},
    {10.0, 0.2, 2.3},
    {20.0, 0.32, 2.8},
    {30.0, 0.48, 3.3},
    {40.0, 0.64, 3.9},
    {50.0, 0.8, 4.4},
    {60.0, 0.92, 4.9},
    {70.0, 1.115, 5.5},
    {80.0, 1.27, 6.0},
    {90.0, 1.42, 6.6},
    {100.0, 1.57, 7.1},
    {110.0, 1.725, 7.6},
    {120.0, 1.89, 8.1},
    {130.0, 2.03, 8.6},
    {140.0, 2.17, 9.2},
    {150.0, 2.35, 9.8},
    {160.0, 2.49, 10.3},
    {170.0, 2.65, 10.8},
    {180.0, 2.77, 11.3},
};

static const ServoCalibrationPoint S07_CALIBRATION[] = {
    // a [deg], V [V], duty [%].
    {0.0, 0.04, 1.8},
    {10.0, 0.2, 2.4},
    {20.0, 0.36, 2.9},
    {30.0, 0.52, 3.5},
    {40.0, 0.64, 4.0},
    {50.0, 0.8, 4.5},
    {60.0, 0.96, 5.1},
    {70.0, 1.13, 5.6},
    {80.0, 1.29, 6.2},
    {90.0, 1.45, 6.7},
    {100.0, 1.61, 7.3},
    {110.0, 1.77, 7.9},
    {120.0, 1.91, 8.4},
    {130.0, 2.09, 8.9},
    {140.0, 2.23, 9.5},
    {150.0, 2.37, 10.0},
    {160.0, 2.53, 10.5},
    {170.0, 2.67, 11.1},
    {180.0, 2.83, 11.6},
};

static const ServoCalibrationPoint S08_CALIBRATION[] = {
    // a [deg], V [V], duty [%].
    {0.0, 0.04, 1.8},
    {10.0, 0.2, 2.3},
    {20.0, 0.34, 2.9},
    {30.0, 0.48, 3.3},
    {40.0, 0.61, 3.8},
    {50.0, 0.76, 4.4},
    {60.0, 0.925, 5.0},
    {70.0, 1.09, 5.4},
    {80.0, 1.25, 6.0},
    {90.0, 1.42, 6.6},
    {100.0, 1.61, 7.3},
    {110.0, 1.77, 7.8},
    {120.0, 1.93, 8.4},
    {130.0, 2.09, 9.0},
    {140.0, 2.25, 9.5},
    {150.0, 2.41, 10.1},
    {160.0, 2.55, 10.5},
    {170.0, 2.69, 11.1},
    {180.0, 2.85, 11.7},
};

static const ServoCalibrationPoint S09_CALIBRATION[] = {
    // a [deg], V [V], duty [%].
    {0.0, 0.04, 1.8},
    {10.0, 0.2, 2.3},
    {20.0, 0.32, 2.8},
    {30.0, 0.48, 3.3},
    {40.0, 0.6, 3.8},
    {50.0, 0.77, 4.4},
    {60.0, 0.92, 5.0},
    {70.0, 1.11, 5.5},
    {80.0, 1.27, 6.1},
    {90.0, 1.41, 6.6},
    {100.0, 1.59, 7.2},
    {110.0, 1.75, 7.8},
    {120.0, 1.89, 8.3},
    {130.0, 2.09, 8.9},
    {140.0, 2.22, 9.4},
    {150.0, 2.37, 10.0},
    {160.0, 2.53, 10.5},
    {170.0, 2.67, 11.1},
    {180.0, 2.81, 11.6},
};

static const ServoCalibrationPoint S10_CALIBRATION[] = {
    // a [deg], V [V], duty [%].
    {0.0, 0.04, 1.8},
    {10.0, 0.2, 2.3},
    {20.0, 0.32, 2.8},
    {30.0, 0.48, 3.3},
    {40.0, 0.6, 3.8},
    {50.0, 0.76, 4.3},
    {60.0, 0.91, 4.8},
    {70.0, 1.07, 5.3},
    {80.0, 1.21, 5.9},
    {90.0, 1.37, 6.4},
    {100.0, 1.51, 6.9},
    {110.0, 1.67, 7.4},
    {120.0, 1.81, 7.9},
    {130.0, 1.95, 8.4},
    {140.0, 2.11, 9.0},
    {150.0, 2.25, 9.5},
    {160.0, 2.41, 10.1},
    {170.0, 2.55, 10.6},
    {180.0, 2.69, 11.1},
};

static const ServoCalibrationPoint S11_CALIBRATION[] = {
    // a [deg], V [V], duty [%].
    {0.0, 0.04, 1.8},
    {10.0, 0.2, 2.3},
    {20.0, 0.34, 2.9},
    {30.0, 0.48, 3.4},
    {40.0, 0.64, 3.9},
    {50.0, 0.8, 4.4},
    {60.0, 0.96, 5.0},
    {70.0, 1.13, 5.5},
    {80.0, 1.29, 6.1},
    {90.0, 1.44, 6.6},
    {100.0, 1.57, 7.1},
    {110.0, 1.73, 7.7},
    {120.0, 1.85, 8.2},
    {130.0, 2.01, 8.7},
    {140.0, 2.17, 9.2},
    {150.0, 2.31, 9.8},
    {160.0, 2.47, 10.3},
    {170.0, 2.61, 10.8},
    {180.0, 2.77, 11.4},
};

static const ServoCalibrationPoint S12_CALIBRATION[] = {
    // a [deg], V [V], duty [%].
    {0.0, 0.04, 1.8},
    {10.0, 0.2, 2.3},
    {20.0, 0.34, 2.9},
    {30.0, 0.48, 3.4},
    {40.0, 0.64, 3.9},
    {50.0, 0.8, 4.5},
    {60.0, 0.94, 5.0},
    {70.0, 1.09, 5.4},
    {80.0, 1.24, 5.9},
    {90.0, 1.41, 6.5},
    {100.0, 1.55, 7.0},
    {110.0, 1.69, 7.5},
    {120.0, 1.85, 8.1},
    {130.0, 2.01, 8.7},
    {140.0, 2.17, 9.2},
    {150.0, 2.33, 9.7},
    {160.0, 2.45, 10.3},
    {170.0, 2.61, 10.8},
    {180.0, 2.77, 11.4},
};

// Source: Servo number -_ leg to joint.xlsx; matches Servo Pins.xlsx.
const ServoConfiguration ROBOT_SERVO_CONFIGURATION = {
    {
        {
            // FL: hip roll, hip pitch, knee pitch.
            {"S13", {S13_CALIBRATION, sizeof(S13_CALIBRATION) / sizeof(S13_CALIBRATION[0])}, UNCONFIGURED_MAPPING, UNCONFIGURED_LIMITS, {0.0, 0.0}},
            {"S14", {S14_CALIBRATION, sizeof(S14_CALIBRATION) / sizeof(S14_CALIBRATION[0])}, UNCONFIGURED_MAPPING, UNCONFIGURED_LIMITS, {TEMP_OFFSET_FEEDBACK_V, TEMP_OFFSET_PWM_US}},
            {"S03", {S03_CALIBRATION, sizeof(S03_CALIBRATION) / sizeof(S03_CALIBRATION[0])}, UNCONFIGURED_MAPPING, UNCONFIGURED_LIMITS, {0.0, 0.0}},
        },
        {
            // FR: hip roll, hip pitch, knee pitch.
            {"S04", {S04_CALIBRATION, sizeof(S04_CALIBRATION) / sizeof(S04_CALIBRATION[0])}, UNCONFIGURED_MAPPING, UNCONFIGURED_LIMITS, {0.0, 0.0}},
            {"S05", {S05_CALIBRATION, sizeof(S05_CALIBRATION) / sizeof(S05_CALIBRATION[0])}, UNCONFIGURED_MAPPING, UNCONFIGURED_LIMITS, {0.0, 0.0}},
            {"S06", {S06_CALIBRATION, sizeof(S06_CALIBRATION) / sizeof(S06_CALIBRATION[0])}, UNCONFIGURED_MAPPING, UNCONFIGURED_LIMITS, {0.0, 0.0}},
        },
        {
            // RL: hip roll, hip pitch, knee pitch.
            {"S07", {S07_CALIBRATION, sizeof(S07_CALIBRATION) / sizeof(S07_CALIBRATION[0])}, UNCONFIGURED_MAPPING, UNCONFIGURED_LIMITS, {0.0, 0.0}},
            {"S08", {S08_CALIBRATION, sizeof(S08_CALIBRATION) / sizeof(S08_CALIBRATION[0])}, UNCONFIGURED_MAPPING, UNCONFIGURED_LIMITS, {0.0, 0.0}},
            {"S09", {S09_CALIBRATION, sizeof(S09_CALIBRATION) / sizeof(S09_CALIBRATION[0])}, UNCONFIGURED_MAPPING, UNCONFIGURED_LIMITS, {0.0, 0.0}},
        },
        {
            // RR: hip roll, hip pitch, knee pitch.
            {"S10", {S10_CALIBRATION, sizeof(S10_CALIBRATION) / sizeof(S10_CALIBRATION[0])}, UNCONFIGURED_MAPPING, UNCONFIGURED_LIMITS, {0.0, 0.0}},
            {"S11", {S11_CALIBRATION, sizeof(S11_CALIBRATION) / sizeof(S11_CALIBRATION[0])}, UNCONFIGURED_MAPPING, UNCONFIGURED_LIMITS, {0.0, 0.0}},
            {"S12", {S12_CALIBRATION, sizeof(S12_CALIBRATION) / sizeof(S12_CALIBRATION[0])}, UNCONFIGURED_MAPPING, UNCONFIGURED_LIMITS, {0.0, 0.0}},
        },
    },
    50 // Frequency used for every PWM calibration table [Hz].
};

// Confirmed clearances [physical servo deg]: {HOME, OTHER}, inward from each stop.
// Rows FL/FR/RL/RR; columns hip roll, hip pitch, knee pitch.
const ServoJointClearance ROBOT_JOINT_CLEARANCES[LEG_COUNT][JOINT_COUNT] = {
    {{10.0, 10.0}, {5.0, 5.0}, {5.0, 5.0}}, // FL.
    {{10.0, 10.0}, {5.0, 5.0}, {5.0, 5.0}}, // FR.
    {{10.0, 10.0}, {5.0, 5.0}, {5.0, 5.0}}, // RL.
    {{10.0, 10.0}, {5.0, 5.0}, {5.0, 5.0}}  // RR.
};

// Subtracting dV from all table rows is equivalent to looking up V + dV.
int servo_configuration_angle_from_feedback(const ServoJointConfiguration *servo,
                                            double voltage_V, double *angle_deg)
{
    if (!servo || !isfinite(servo->temporary_offsets.feedback_V) || !isfinite(voltage_V) || voltage_V < 0 || !servo_calibration_is_valid(&servo->feedback))
        return 0;
    const ServoCalibrationPoint *p = servo->feedback.points;
    unsigned int last = servo->feedback.point_count - 1;
    if (fmin(p[0].feedback_V, p[last].feedback_V) - servo->temporary_offsets.feedback_V < 0)
        return 0;
    return servo_angle_from_feedback(&servo->feedback,
                                     voltage_V + servo->temporary_offsets.feedback_V, angle_deg);
}

// Keep the final pulse within the original measured pulse range; never clamp it.
int servo_configuration_pulse_from_angle(const ServoJointConfiguration *servo,
                                         double angle_deg, unsigned int frequency_hz, double *pulse_us)
{
    double base;
    if (!servo || !pulse_us || !isfinite(servo->temporary_offsets.pwm_us) || !servo_pulse_from_angle(&servo->feedback, angle_deg, frequency_hz, &base))
        return 0;
    const ServoCalibrationPoint *p = servo->feedback.points;
    unsigned int last = servo->feedback.point_count - 1;
    double scale = 10000.0 / frequency_hz;
    double low = fmin(p[0].pwm_duty_percent, p[last].pwm_duty_percent) * scale;
    double high = fmax(p[0].pwm_duty_percent, p[last].pwm_duty_percent) * scale;
    double corrected = base + servo->temporary_offsets.pwm_us;
    if (!isfinite(corrected) || corrected < low || corrected > high)
        return 0;
    *pulse_us = corrected;
    return 1;
}

static void prepare_limits(ServoJointConfiguration *servo, double a_other,
                           const ServoJointClearance *clearance)
{
    double a_0 = servo->mapping.servo_home_deg;
    int s_a = servo->mapping.servo_away_sign;
    if (!isfinite(clearance->home_deg) || !isfinite(clearance->other_deg) || clearance->home_deg < 0 || clearance->other_deg < 0 || clearance->home_deg + clearance->other_deg >= fabs(a_other - a_0))
        return;

    // Move inward from each labelled stop; HOME is not necessarily the minimum.
    double a_H = a_0 + s_a * clearance->home_deg;
    double a_O = a_other - s_a * clearance->other_deg;
    ServoJointLimits limits = {0, fmin(a_H, a_O), fmax(a_H, a_O), NAN, NAN};
    if (joint_limits_from_servo_limits(&servo->mapping, limits.servo_min_deg,
                                       limits.servo_max_deg, &limits.joint_min_rad, &limits.joint_max_rad) != JOINT_MAPPING_OK)
        return;
    limits.available = 1;
    servo->limits = limits;
}

// Use the same corrected conversion for live feedback, HOME and OTHER.
static int prepare_joint(ServoJointConfiguration *servo, int leg, int joint)
{
    servo->mapping = UNCONFIGURED_MAPPING;
    servo->limits = UNCONFIGURED_LIMITS;
    const InstalledJointEndpoints *endpoints = &ROBOT_INSTALLED_ENDPOINTS[leg][joint];
    const JointCadReference *cad = &ROBOT_GEOMETRY.joint[leg][joint];
    if (!servo->servo_id || !endpoints->servo_id || strcmp(servo->servo_id, endpoints->servo_id) != 0 || !endpoints->home.recorded || !endpoints->other.recorded || !cad->verified)
        return 0;

    double a_0, a_other;
    if (!servo_configuration_angle_from_feedback(servo, endpoints->home.voltage_V, &a_0) || !servo_configuration_angle_from_feedback(servo, endpoints->other.voltage_V, &a_other))
        return 0;
    if (joint_mapping_initialize(&servo->mapping, a_0, a_other,
                                 cad->cad_home_rad, cad->model_home_rad, cad->cad_away_sign,
                                 cad->model_away_sign, cad->servo_to_cad_ratio) != JOINT_MAPPING_OK)
        return 0;
    prepare_limits(servo, a_other, &ROBOT_JOINT_CLEARANCES[leg][joint]);
    return 1;
}

unsigned int servo_configuration_prepare(ServoConfiguration *out)
{
    if (!out)
        return 0;
    *out = ROBOT_SERVO_CONFIGURATION;
    unsigned int mapped = 0;
    for (int leg = 0; leg < LEG_COUNT; leg++)
        for (int joint = 0; joint < JOINT_COUNT; joint++)
            mapped += prepare_joint(&out->joint[leg][joint], leg, joint);
    return mapped;
}

// Validate a candidate first, so rejected adjustments cannot partly change calibration.
const char *servo_configuration_set_s14_offsets(ServoConfiguration *out,
                                                double feedback_V, double pwm_us)
{
    if (!out || !isfinite(feedback_V) || !isfinite(pwm_us))
        return "OFFSETS_MUST_BE_FINITE";
    ServoJointConfiguration candidate = out->joint[LEG_FL][JOINT_HIP_PITCH];
    if (!candidate.servo_id || strcmp(candidate.servo_id, "S14") != 0 || !servo_calibration_is_valid(&candidate.feedback))
        return "S14_TABLE_UNAVAILABLE";
    const ServoCalibrationPoint *p = candidate.feedback.points;
    unsigned int last = candidate.feedback.point_count - 1;
    if (fmin(p[0].feedback_V, p[last].feedback_V) - feedback_V < 0)
        return "OFFSET_MAKES_TABLE_VOLTAGE_NEGATIVE";
    candidate.temporary_offsets = {feedback_V, pwm_us};
    if (!prepare_joint(&candidate, LEG_FL, JOINT_HIP_PITCH) || !candidate.limits.available)
        return "OFFSET_INVALIDATES_HOME_OTHER_OR_LIMITS";
    double pulse;
    if (!servo_configuration_pulse_from_angle(&candidate, candidate.limits.servo_min_deg,
                                              out->pwm_calibration_frequency_hz, &pulse) ||
        !servo_configuration_pulse_from_angle(&candidate, candidate.limits.servo_max_deg,
                                              out->pwm_calibration_frequency_hz, &pulse))
        return "OFFSET_EXCEEDS_CALIBRATED_PWM_RANGE";
    out->joint[LEG_FL][JOINT_HIP_PITCH] = candidate;
    return NULL;
}
