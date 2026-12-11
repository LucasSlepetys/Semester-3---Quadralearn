/*
 * Capture consumes Feedback snapshots; it never pauses acquisition.
 * All three selected windows must start after the request and have valid a/V.
 * Accept copies the frozen voltages, so later leg motion cannot change the preview.
 * A failure affects only this capture attempt; accepted records remain unchanged.
 */
#include "endpoint_capture.h"
#include "servo_calibration.h"
#include <math.h>
#include <string.h>

static EndpointPreview preview;
static InstalledJointEndpoints records[LEG_COUNT][JOINT_COUNT];
static unsigned int next_id;
static unsigned int ignored;

static InstalledEndpoint load_endpoint(const InstalledEndpoint *saved, const ServoCalibration *table)
{
    InstalledEndpoint result = {0, NAN};
    double a;
    if (saved->recorded && servo_angle_from_feedback(table, saved->voltage_V, &a)) result = *saved;
    else if (saved->recorded) ignored++;
    return result;
}

void endpoint_capture_initialize(const ServoConfiguration *servos,
    const InstalledJointEndpoints stored[LEG_COUNT][JOINT_COUNT])
{
    memset(&preview, 0, sizeof(preview));
    preview.leg = LEG_NONE;
    preview.affected_joint = JOINT_NONE;
    preview.code = "IDLE";
    next_id = ignored = 0;
    for (int leg = 0; leg < LEG_COUNT; leg++) for (int joint = 0; joint < JOINT_COUNT; joint++) {
        const ServoJointConfiguration *servo = &servos->joint[leg][joint];
        const InstalledJointEndpoints *saved = &stored[leg][joint];
        InstalledJointEndpoints *r = &records[leg][joint];
        r->servo_id = servo->servo_id;
        r->home = r->other = {0, NAN};
        if (saved->servo_id == NULL || servo->servo_id == NULL || strcmp(saved->servo_id, servo->servo_id) != 0) {
            ignored += (saved->home.recorded != 0) + (saved->other.recorded != 0);
            continue;
        }
        r->home = load_endpoint(&saved->home, &servo->feedback);
        r->other = load_endpoint(&saved->other, &servo->feedback);
    }
}

const char *endpoint_capture_request(LegId leg, CaptureEndpoint endpoint, uint64_t now_us)
{
    if (leg < LEG_FL || leg >= LEG_COUNT || (endpoint != CAPTURE_HOME && endpoint != CAPTURE_OTHER)) return "INVALID_SELECTION";
    if (preview.state == CAPTURE_WAITING || preview.state == CAPTURE_READY) return "PREVIEW_ALREADY_ACTIVE";
    memset(&preview, 0, sizeof(preview));
    if (++next_id == 0) ++next_id;
    preview.preview_id = next_id;
    preview.leg = leg;
    preview.endpoint = endpoint;
    preview.requested_at_us = now_us;
    preview.state = CAPTURE_WAITING;
    preview.code = "WAITING_FOR_FRESH_WINDOW";
    preview.affected_joint = JOINT_NONE;
    return "OK";
}

static void fail(const char *code, int joint)
{
    preview.state = CAPTURE_FAILED;
    preview.code = code;
    preview.affected_joint = (JointId)joint;
}

void endpoint_capture_update(const FeedbackDiagnosticSnapshot *data, uint64_t now_us,
                             uint64_t max_age_us, uint64_t timeout_us)
{
    if (preview.state != CAPTURE_WAITING) return;
    if (now_us < preview.requested_at_us) { fail("CLOCK_RESTARTED", JOINT_NONE); return; }
    if (now_us - preview.requested_at_us >= timeout_us) { fail("PREVIEW_TIMEOUT", preview.affected_joint); return; }
    int waiting = JOINT_NONE;
    for (int joint = 0; joint < JOINT_COUNT; joint++) {
        const FeedbackJointDiagnostic *d = &data->joint[preview.leg][joint];
        if (d->setup_problem != FEEDBACK_PROBLEM_NONE && d->setup_problem != FEEDBACK_PROBLEM_MAPPING_MISSING) {
            fail("FEEDBACK_SETUP", joint); return;
        }
        if (d->problem == FEEDBACK_PROBLEM_ADC_READ || d->problem == FEEDBACK_PROBLEM_INVALID_SAMPLE) {
            fail("ADC_READING_FAILED", joint); return;
        }
        if (d->samples_required == 0 || d->samples_collected < d->samples_required ||
            d->oldest_sample_at_us < preview.requested_at_us) {
            if (waiting == JOINT_NONE) waiting = joint;
            continue;
        }
        if (d->voltage_quality != MEASUREMENT_VALID || d->servo_angle_quality != MEASUREMENT_VALID ||
            !isfinite(d->mean_voltage_V) || !isfinite(d->servo_angle_deg)) {
            fail("VOLTAGE_OR_ANGLE_INVALID", joint); return;
        }
        if (d->newest_sample_at_us > now_us || now_us - d->newest_sample_at_us > max_age_us) {
            if (waiting == JOINT_NONE) waiting = joint;
        }
    }
    if (waiting != JOINT_NONE) {
        preview.affected_joint = (JointId)waiting;
        return;
    }
    for (int joint = 0; joint < JOINT_COUNT; joint++) preview.joint[joint] = data->joint[preview.leg][joint];
    preview.ready_at_us = now_us;
    preview.affected_joint = JOINT_NONE;
    preview.code = "PREVIEW_READY";
    preview.state = CAPTURE_READY;
}

const char *endpoint_capture_accept(unsigned int id)
{
    if (preview.state != CAPTURE_READY) return "NO_READY_PREVIEW";
    if (id != preview.preview_id) return "PREVIEW_ID_MISMATCH";
    for (int joint = 0; joint < JOINT_COUNT; joint++) {
        InstalledJointEndpoints *r = &records[preview.leg][joint];
        InstalledEndpoint *endpoint = preview.endpoint == CAPTURE_HOME ? &r->home : &r->other;
        endpoint->recorded = 1;
        endpoint->voltage_V = preview.joint[joint].mean_voltage_V;
    }
    preview.state = CAPTURE_IDLE;
    preview.code = "SAVED_IN_RAM";
    return "OK";
}

const char *endpoint_capture_discard(unsigned int id)
{
    if (preview.state == CAPTURE_IDLE) return "NO_ACTIVE_PREVIEW";
    if (id != preview.preview_id) return "PREVIEW_ID_MISMATCH";
    preview.state = CAPTURE_IDLE;
    preview.code = "DISCARDED";
    return "OK";
}

const EndpointPreview *endpoint_capture_preview(void) { return &preview; }
const InstalledJointEndpoints (*endpoint_capture_records(void))[JOINT_COUNT] { return records; }
unsigned int endpoint_capture_ignored_stored_records(void) { return ignored; }
