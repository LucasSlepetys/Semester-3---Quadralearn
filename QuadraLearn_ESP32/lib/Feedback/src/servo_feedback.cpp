/*
 * Feedback visits all due joints per update and keeps each joint's latest N ADC samples.
 * It publishes voltage diagnostics, then physical a, then mathematical q if mapped.
 * Snapshots are cached copies; failed readings never change PWM or walking state.
 * Diagram: tab 09, sampling FB05-FB14 and shared records FB15-FB26.
 */
#include "servo_feedback.h"
#include "servo_calibration.h"
#include "joint_mapping.h"
#include "internal/feedback_adc.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

typedef struct
{
    int adc_ready;
    int attempted;
    uint64_t last_attempt_us;
    uint64_t centre_time_us;
    unsigned int count;
    unsigned int next;
    double voltage_V[FEEDBACK_WINDOW_CAPACITY];
    uint64_t time_us[FEEDBACK_WINDOW_CAPACITY];
    FeedbackProblem calibration_problem;
} JointSamplingState;

static const FeedbackSettings *acquisition;
static const ServoConfiguration *servos;
static JointSamplingState sampling[LEG_COUNT][JOINT_COUNT];
static JointFeedbackSnapshot angles;
static FeedbackDiagnosticSnapshot diagnostics;
static unsigned int next_joint;

static void reset_records(const FeedbackSettings *settings)
{
    memset(sampling, 0, sizeof(sampling));
    memset(&angles, 0, sizeof(angles));
    memset(&diagnostics, 0, sizeof(diagnostics));
    next_joint = 0;
    for (int leg = 0; leg < LEG_COUNT; leg++)
    {
        for (int joint = 0; joint < JOINT_COUNT; joint++)
        {
            FeedbackJointDiagnostic *d = &diagnostics.joint[leg][joint];
            angles.joint[leg][joint].value_rad = NAN;
            d->mean_voltage_V = d->min_voltage_V = d->max_voltage_V = NAN;
            d->servo_angle_deg = NAN;
            d->samples_required = settings == NULL ? 0 : settings->average_count;
            d->setup_problem = d->problem = FEEDBACK_PROBLEM_INVALID_SETTINGS;
        }
    }
}

static int settings_are_valid(const FeedbackSettings *settings)
{
    return settings != NULL && settings->sample_period_us > 0 && settings->average_count > 0 && settings->average_count <= FEEDBACK_WINDOW_CAPACITY && settings->adc_resolution_bits == 12 && settings->adc_attenuation >= FEEDBACK_ADC_ATTENUATION_0_DB && settings->adc_attenuation <= FEEDBACK_ADC_ATTENUATION_12_DB;
}

static int pin_is_duplicated(int pin)
{
    int occurrences = 0;
    for (int leg = 0; leg < LEG_COUNT; leg++)
    {
        for (int joint = 0; joint < JOINT_COUNT; joint++)
        {
            if (acquisition->gpio[leg][joint] == pin)
                occurrences++;
        }
    }
    return occurrences > 1;
}

FeedbackInitCode servo_feedback_initialize(const FeedbackSettings *settings,
                                           const ServoConfiguration *servo_config)
{
    acquisition = NULL;
    servos = NULL;
    reset_records(settings);
    feedback_adc_reset();
    if (!settings_are_valid(settings) || servo_config == NULL)
    {
        diagnostics.init_code = FEEDBACK_INVALID_SETTINGS;
        return diagnostics.init_code;
    }
    acquisition = settings;
    servos = servo_config;
    int ready_channels = 0;
    int hardware_failures = 0;
    int partial = 0;

    for (int leg = 0; leg < LEG_COUNT; leg++)
    {
        for (int joint = 0; joint < JOINT_COUNT; joint++)
        {
            JointSamplingState *s = &sampling[leg][joint];
            FeedbackJointDiagnostic *d = &diagnostics.joint[leg][joint];
            const ServoJointConfiguration *servo = &servos->joint[leg][joint];
            int pin = acquisition->gpio[leg][joint];
            FeedbackProblem problem;
            if (pin == FEEDBACK_GPIO_UNCONFIGURED)
                problem = FEEDBACK_PROBLEM_PIN_UNCONFIGURED;
            else if (pin < 0)
                problem = FEEDBACK_PROBLEM_INVALID_PIN;
            else if (pin_is_duplicated(pin))
                problem = FEEDBACK_PROBLEM_DUPLICATE_PIN;
            else
                problem = feedback_adc_configure(pin, acquisition);

            if (problem == FEEDBACK_PROBLEM_NONE)
            {
                s->adc_ready = 1;
                ready_channels++;
                if (servo->feedback.points == NULL || servo->feedback.point_count == 0)
                    s->calibration_problem = FEEDBACK_PROBLEM_CALIBRATION_MISSING;
                else if (!servo_calibration_is_valid(&servo->feedback))
                    s->calibration_problem = FEEDBACK_PROBLEM_CALIBRATION_INVALID;
                problem = s->calibration_problem;
                if (problem == FEEDBACK_PROBLEM_NONE && !joint_mapping_is_available(&servo->mapping))
                    problem = FEEDBACK_PROBLEM_MAPPING_MISSING;
            }
            else if (problem == FEEDBACK_PROBLEM_ADC_SETUP)
            {
                hardware_failures++;
            }
            d->setup_problem = problem;
            d->problem = problem == FEEDBACK_PROBLEM_NONE ? FEEDBACK_PROBLEM_WARMING_UP : problem;
            if (problem != FEEDBACK_PROBLEM_NONE)
                partial = 1;
        }
    }
    diagnostics.init_code = ready_channels == 0 && hardware_failures > 0 ? FEEDBACK_HARDWARE_SETUP_FAILED
                                                                         : (partial ? FEEDBACK_PARTIAL : FEEDBACK_READY);
    return diagnostics.init_code;
}

static void invalidate_read(int leg, int joint, FeedbackProblem problem, MeasurementQuality quality)
{
    JointSamplingState *s = &sampling[leg][joint];
    FeedbackJointDiagnostic *d = &diagnostics.joint[leg][joint];
    s->count = s->next = 0;
    d->samples_collected = 0;
    d->voltage_quality = d->servo_angle_quality = quality;
    d->problem = problem;
    angles.joint[leg][joint].quality = quality;
    // Previous values and their times remain available, but are explicitly invalid.
}

static uint64_t update_window(int leg, int joint, double voltage_V, uint64_t time_us)
{
    JointSamplingState *s = &sampling[leg][joint];
    FeedbackJointDiagnostic *d = &diagnostics.joint[leg][joint];
    unsigned int N = acquisition->average_count;
    s->voltage_V[s->next] = voltage_V;
    s->time_us[s->next] = time_us;
    s->next = (s->next + 1) % N;
    if (s->count < N)
        s->count++;
    unsigned int oldest = s->count == N ? s->next : 0;
    uint64_t first_time_us = s->time_us[oldest];
    double sum_V = 0;
    double min_V = s->voltage_V[0];
    double max_V = min_V;
    uint64_t mean_offset_us = 0;
    uint64_t remainders = 0;
    for (unsigned int i = 0; i < s->count; i++)
    {
        sum_V += s->voltage_V[i];
        min_V = fmin(min_V, s->voltage_V[i]);
        max_V = fmax(max_V, s->voltage_V[i]);
        // Mean(t) = oldest + mean(t - oldest). Split division avoids integer overflow.
        uint64_t offset_us = s->time_us[i] - first_time_us;
        mean_offset_us += offset_us / s->count;
        remainders += offset_us % s->count;
    }
    d->mean_voltage_V = sum_V / s->count; // V_mean = sum(latest samples) / count.
    d->min_voltage_V = min_V;
    d->max_voltage_V = max_V;
    d->voltage_quality = MEASUREMENT_VALID;
    d->samples_collected = s->count;
    d->oldest_sample_at_us = first_time_us;
    d->newest_sample_at_us = time_us;
    return first_time_us + mean_offset_us + remainders / s->count;
}

static void convert_window(int leg, int joint, uint64_t centre_time_us)
{
    FeedbackJointDiagnostic *d = &diagnostics.joint[leg][joint];
    AngleMeasurement *q = &angles.joint[leg][joint];
    const ServoJointConfiguration *servo = &servos->joint[leg][joint];
    FeedbackProblem table_problem = sampling[leg][joint].calibration_problem;
    if (table_problem != FEEDBACK_PROBLEM_NONE)
    {
        d->problem = table_problem;
        d->servo_angle_quality = q->quality = table_problem == FEEDBACK_PROBLEM_CALIBRATION_MISSING
                                                  ? MEASUREMENT_UNAVAILABLE
                                                  : MEASUREMENT_CONVERSION_ERROR;
        return;
    }
    double a;
    if (!servo_configuration_angle_from_feedback(servo, d->mean_voltage_V, &a))
    {
        d->problem = FEEDBACK_PROBLEM_OUTSIDE_CALIBRATION;
        d->servo_angle_quality = q->quality = MEASUREMENT_CONVERSION_ERROR;
        return;
    }
    d->servo_angle_deg = a;
    d->servo_angle_at_us = centre_time_us;
    d->servo_angle_quality = MEASUREMENT_VALID;

    double q_rad = NAN;
    JointMappingResult result = joint_angle_from_servo(&servo->mapping, a, &q_rad);
    if (result == JOINT_MAPPING_UNAVAILABLE)
    {
        d->problem = FEEDBACK_PROBLEM_MAPPING_MISSING;
        q->quality = MEASUREMENT_UNAVAILABLE;
    }
    else if (result != JOINT_MAPPING_OK || !isfinite(q_rad))
    {
        d->problem = FEEDBACK_PROBLEM_MAPPING_CONVERSION;
        q->quality = MEASUREMENT_CONVERSION_ERROR;
    }
    else
    {
        q->value_rad = q_rad; // No commanded-joint-limit clamp on a measured angle.
        q->sampled_at_us = centre_time_us;
        q->quality = MEASUREMENT_VALID;
        d->problem = FEEDBACK_PROBLEM_NONE;
    }
}

void servo_feedback_update(uint64_t now_us)
{
    if (acquisition == NULL || servos == NULL)
        return;
    const unsigned int joint_count = LEG_COUNT * JOINT_COUNT;
    const unsigned int start_joint = next_joint;
    for (unsigned int offset = 0; offset < joint_count; offset++)
    {
        unsigned int index = (start_joint + offset) % joint_count;
        int leg = index / JOINT_COUNT;
        int joint = index % JOINT_COUNT;
        JointSamplingState *s = &sampling[leg][joint];
        if (!s->adc_ready)
            continue;
        if (s->attempted && (now_us < s->last_attempt_us || now_us - s->last_attempt_us < acquisition->sample_period_us))
            continue;
        s->attempted = 1;
        s->last_attempt_us = now_us; // Schedule from this attempt; never replay missed samples.
        next_joint = (index + 1) % joint_count;

        double voltage_V;
        uint64_t sample_time_us;
        if (!feedback_adc_read(acquisition->gpio[leg][joint], &voltage_V, &sample_time_us))
        {
            invalidate_read(leg, joint, FEEDBACK_PROBLEM_ADC_READ, MEASUREMENT_READ_ERROR);
            continue;
        }
        FeedbackJointDiagnostic *d = &diagnostics.joint[leg][joint];
        if (!isfinite(voltage_V) || voltage_V < 0 || (s->count > 0 && sample_time_us < d->newest_sample_at_us))
        {
            invalidate_read(leg, joint, FEEDBACK_PROBLEM_INVALID_SAMPLE, MEASUREMENT_INVALID_VALUE);
            continue;
        }
        uint64_t centre_time_us = update_window(leg, joint, voltage_V, sample_time_us);
        s->centre_time_us = centre_time_us;
        if (!isfinite(d->mean_voltage_V))
        {
            invalidate_read(leg, joint, FEEDBACK_PROBLEM_INVALID_SAMPLE, MEASUREMENT_INVALID_VALUE);
        }
        else if (s->count < acquisition->average_count)
        {
            d->servo_angle_quality = angles.joint[leg][joint].quality = MEASUREMENT_UNAVAILABLE;
            d->problem = FEEDBACK_PROBLEM_WARMING_UP;
        }
        else
        {
            convert_window(leg, joint, centre_time_us);
        }
    }
}

// Reconvert the existing voltage window after a permitted calibration adjustment.
void servo_feedback_refresh_joint(LegId leg, JointId joint)
{
    if (!acquisition || !servos || leg < 0 || leg >= LEG_COUNT || joint < 0 || joint >= JOINT_COUNT)
        return;
    JointSamplingState *s = &sampling[leg][joint];
    if (s->count >= acquisition->average_count)
        convert_window(leg, joint, s->centre_time_us);
}

void servo_feedback_get_snapshot(JointFeedbackSnapshot *out)
{
    if (out != NULL)
        *out = angles;
}

void servo_feedback_get_diagnostics(FeedbackDiagnosticSnapshot *out)
{
    if (out != NULL)
        *out = diagnostics;
}