/**
 * Bench-only whole-leg previews and accepted endpoint records in RAM.
 * Request a fresh window, update without waiting, then accept the frozen preview.
 * No ADC access, PWM, motion limits or mathematical mapping in this module.
 * Diagram: 10 steps 2-5, accept / discard and export.
 */
#ifndef QUADRALEARN_ENDPOINT_CAPTURE_H
#define QUADRALEARN_ENDPOINT_CAPTURE_H
#include "servo_feedback.h"
#include "installed_endpoints.h"

typedef enum { CAPTURE_HOME, CAPTURE_OTHER } CaptureEndpoint;
typedef enum { CAPTURE_IDLE, CAPTURE_WAITING, CAPTURE_READY, CAPTURE_FAILED } CaptureState;
typedef struct {
    CaptureState state;
    unsigned int preview_id;
    LegId leg;
    CaptureEndpoint endpoint;
    uint64_t requested_at_us;
    uint64_t ready_at_us;
    const char *code;
    JointId affected_joint;
    FeedbackJointDiagnostic joint[JOINT_COUNT]; /**< Frozen only when READY. */
} EndpointPreview;

/** Load configured records into RAM only when their servo IDs and voltages match. */
void endpoint_capture_initialize(const ServoConfiguration *servos,
    const InstalledJointEndpoints stored[LEG_COUNT][JOINT_COUNT]);

/** Return OK or a reason; an existing WAITING/READY preview is never overwritten. */
const char *endpoint_capture_request(LegId leg, CaptureEndpoint endpoint, uint64_t now_us);

/** Inspect one cached snapshot. Wait across calls until all windows are new and usable. */
void endpoint_capture_update(const FeedbackDiagnosticSnapshot *data, uint64_t now_us,
                             uint64_t max_age_us, uint64_t timeout_us);

/** Save exactly the READY preview for all 3 joints together, using its preview ID. */
const char *endpoint_capture_accept(unsigned int preview_id);
/** Cancel a pending/frozen/failed preview without changing accepted records. */
const char *endpoint_capture_discard(unsigned int preview_id);

/** Read-only bench records; the caller must not modify them. */
const EndpointPreview *endpoint_capture_preview(void);
const InstalledJointEndpoints (*endpoint_capture_records(void))[JOINT_COUNT];
unsigned int endpoint_capture_ignored_stored_records(void);
#endif
