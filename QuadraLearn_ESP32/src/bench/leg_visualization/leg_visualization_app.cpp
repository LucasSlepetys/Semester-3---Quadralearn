/*
 * Bench-only coordinator: read the shared snapshot, check its age, then call FK.
 * UART sends one selected leg; Feedback continues sampling all twelve joints.
 * Bad readings produce display status, never a new pose or a motor action.
 * Geometry and mapping stay in shared modules; JSON handling stays in this bench.
 */
#include "leg_visualization_app.h"
#include "visualization_settings.h"
#include "hardware_settings.h"
#include "forward_kinematics.h"
#include "communication.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "cJSON.h"
#include <math.h>
#include <string.h>

static const char *MODULE = "leg_visualization";
static const char *LEG_NAMES[] = {"FL", "FR", "RL", "RR"};
static ServoConfiguration installed_servos;
static LegId selected_leg;
static uint32_t session;
static uint64_t last_display_us;

static uint64_t clock_us(void) { return (uint64_t)esp_timer_get_time(); }
static int equal(const char *a, const char *b) { return a != NULL && strcmp(a, b) == 0; }
static const char *field(const cJSON *o, const char *key)
{
    return cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o, key));
}
static const char *quality_name(MeasurementQuality quality)
{
    switch (quality) {
        case MEASUREMENT_VALID: return "VALID";
        case MEASUREMENT_READ_ERROR: return "READ_ERROR";
        case MEASUREMENT_CONVERSION_ERROR: return "CONVERSION_ERROR";
        case MEASUREMENT_INVALID_VALUE: return "INVALID_VALUE";
        default: return "UNAVAILABLE";
    }
}
static cJSON *vector(const double v[3])
{
    cJSON *a = cJSON_CreateArray();
    for (int i = 0; i < 3; i++)
        cJSON_AddItemToArray(a, isfinite(v[i]) ? cJSON_CreateNumber(round(v[i]*1e9)/1e9) : cJSON_CreateNull());
    return a;
}
static cJSON *envelope(const char *type)
{
    cJSON *m = cJSON_CreateObject();
    cJSON_AddNumberToObject(m, "version", 1);
    cJSON_AddStringToObject(m, "type", type);
    cJSON_AddStringToObject(m, "module", MODULE);
    cJSON_AddNumberToObject(m, "session", session);
    return m;
}
static void transmit(cJSON *message)
{
    char *line = cJSON_PrintUnformatted(message);
    if (line != NULL) { communication_queue_line(line); cJSON_free(line); }
    cJSON_Delete(message);
}

static void add_display_settings(cJSON *status)
{
    cJSON *settings = cJSON_AddObjectToObject(status, "settings");
    cJSON_AddNumberToObject(settings, "display_period_us", (double)VISUALIZATION_DISPLAY_PERIOD_US);
    cJSON_AddNumberToObject(settings, "max_feedback_age_us", (double)VISUALIZATION_MAX_FEEDBACK_AGE_US);
    cJSON_AddNumberToObject(settings, "stream_timeout_us", (double)VISUALIZATION_STREAM_TIMEOUT_US);
    cJSON_AddBoolToObject(settings, "pwm_available", 0);

    //A fixed drawing box prevents the axes jumping as the leg moves.
    const LegGeometry *g = &ROBOT_GEOMETRY.leg[selected_leg];
    const double *d = g->hip_roll_to_pitch_M_m;
    double reach = sqrt(d[0]*d[0] + d[1]*d[1] + d[2]*d[2])
        + hypot(g->upper_link_length_m, g->upper_lateral_offset_m)
        + hypot(g->lower_link_length_m, g->lower_lateral_offset_m) + g->ball_radius_m;
    double low[3], high[3];
    for (int i = 0; i < 3; i++) {
        low[i] = g->hip_position_B_m[i] - reach;
        high[i] = g->hip_position_B_m[i] + reach;
    }
    cJSON *geometry = cJSON_AddObjectToObject(status, "geometry");
    if (isfinite(g->ball_radius_m) && g->ball_radius_m > 0)
        cJSON_AddNumberToObject(geometry, "ball_radius_m", g->ball_radius_m);
    else cJSON_AddNullToObject(geometry, "ball_radius_m");
    cJSON_AddItemToObject(geometry, "plot_min_B_m", vector(low));
    cJSON_AddItemToObject(geometry, "plot_max_B_m", vector(high));
}

static cJSON *status_body(uint64_t now_us, int include_settings)
{
    JointFeedbackSnapshot snapshot;
    servo_feedback_get_snapshot(&snapshot); //Cached q, quality and time; no extra ADC reads.
    double q[JOINT_COUNT];
    const char *code = "OK";
    int affected_joint = JOINT_NONE;
    for (int joint = 0; joint < JOINT_COUNT; joint++) {
        const AngleMeasurement *m = &snapshot.joint[selected_leg][joint];
        q[joint] = m->value_rad;
        if (affected_joint != JOINT_NONE) continue;
        if (m->quality != MEASUREMENT_VALID) { code = quality_name(m->quality); affected_joint = joint; }
        else if (!isfinite(m->value_rad)) { code = "INVALID_VALUE"; affected_joint = joint; }
        else if (m->sampled_at_us > now_us || now_us - m->sampled_at_us > VISUALIZATION_MAX_FEEDBACK_AGE_US) {
            code = "STALE_FEEDBACK"; affected_joint = joint;
        }
    }
    LegPointsBody points;
    if (equal(code, "OK") && !leg_forward_kinematics(&ROBOT_GEOMETRY.leg[selected_leg], q, &points))
        code = "FK_UNAVAILABLE";
    int live = equal(code, "OK");

    cJSON *status = cJSON_CreateObject();
    cJSON_AddNumberToObject(status, "now_us", (double)now_us);
    cJSON_AddStringToObject(status, "leg", LEG_NAMES[selected_leg]);
    cJSON_AddBoolToObject(status, "live", live);
    cJSON_AddStringToObject(status, "code", code);
    cJSON_AddNumberToObject(status, "affected_joint", affected_joint);
    cJSON_AddItemToObject(status, "q_rad", vector(q));
    cJSON *quality = cJSON_AddArrayToObject(status, "quality");
    cJSON *times = cJSON_AddArrayToObject(status, "sampled_at_us");
    for (int joint = 0; joint < JOINT_COUNT; joint++) {
        const AngleMeasurement *m = &snapshot.joint[selected_leg][joint];
        cJSON_AddItemToArray(quality, cJSON_CreateString(quality_name(m->quality)));
        cJSON_AddItemToArray(times, cJSON_CreateNumber((double)m->sampled_at_us));
    }
    if (live) {
        cJSON *p = cJSON_AddObjectToObject(status, "points_B_m");
        cJSON_AddItemToObject(p, "H", vector(points.H));
        cJSON_AddItemToObject(p, "P", vector(points.P));
        cJSON_AddItemToObject(p, "K", vector(points.K));
        cJSON_AddItemToObject(p, "F", vector(points.F));
    } else cJSON_AddNullToObject(status, "points_B_m");
    const ServoTemporaryOffsets *offset=&installed_servos.joint[LEG_FL][JOINT_HIP_PITCH].temporary_offsets;
    cJSON *offsets=cJSON_AddObjectToObject(status,"s14_offsets");
    cJSON_AddNumberToObject(offsets,"feedback_V",offset->feedback_V);
    cJSON_AddNumberToObject(offsets,"pwm_us",offset->pwm_us);
    cJSON_AddBoolToObject(offsets,"editable",1); //This bench has no PWM service.
    FeedbackDiagnosticSnapshot diagnostic; servo_feedback_get_diagnostics(&diagnostic);
    const FeedbackJointDiagnostic *s14=&diagnostic.joint[LEG_FL][JOINT_HIP_PITCH];
    if (s14->voltage_quality==MEASUREMENT_VALID)
        cJSON_AddNumberToObject(offsets,"raw_voltage_V",s14->mean_voltage_V);
    else cJSON_AddNullToObject(offsets,"raw_voltage_V");
    if (include_settings) add_display_settings(status);
    return status;
}

static void handle_request(const char *line, int too_long, uint64_t now_us)
{
    cJSON *request = too_long ? NULL : cJSON_ParseWithOpts(line, NULL, 1);
    const cJSON *id = cJSON_GetObjectItemCaseSensitive(request, "id");
    const cJSON *version = cJSON_GetObjectItemCaseSensitive(request, "version");
    const cJSON *params = cJSON_GetObjectItemCaseSensitive(request, "params");
    double request_id = cJSON_IsNumber(id) ? id->valuedouble : 0;
    int valid_id = isfinite(request_id) && request_id >= 1 && request_id <= 2147483647.0 && floor(request_id) == request_id;
    const char *code = "INVALID_REQUEST";
    const char *command = field(request, "command");
    if (too_long) code = "REQUEST_TOO_LONG";
    else if (!cJSON_IsObject(request) || !valid_id || !cJSON_IsObject(params)
        || !cJSON_IsNumber(version) || version->valuedouble != 1 || !equal(field(request,"type"),"request")) code = "INVALID_REQUEST";
    else if (!equal(field(request, "module"), MODULE)) code = "VISUALIZATION_MODULE_ONLY";
    else if (equal(command, "get_status")) code = "OK";
    else if (equal(command, "select_leg")) {
        const char *leg = field(params, "leg");
        code = "INVALID_LEG";
        for (int i = 0; i < LEG_COUNT; i++) if (equal(leg, LEG_NAMES[i])) { selected_leg = (LegId)i; code = "OK"; break; }
    } else if (equal(command, "set_s14_offsets")) {
        const cJSON *s=cJSON_GetObjectItemCaseSensitive(params,"session");
        const cJSON *v=cJSON_GetObjectItemCaseSensitive(params,"feedback_V");
        const cJSON *p=cJSON_GetObjectItemCaseSensitive(params,"pwm_us");
        if (!cJSON_IsNumber(s) || s->valuedouble!=session) code="READ_STATUS_AGAIN";
        else if (!cJSON_IsNumber(v) || !cJSON_IsNumber(p)) code="OFFSETS_MUST_BE_NUMBERS";
        else {
            const char *error=servo_configuration_set_s14_offsets(&installed_servos,v->valuedouble,p->valuedouble);
            code=error ? error : "OK";
            if (!error) servo_feedback_refresh_joint(LEG_FL,JOINT_HIP_PITCH);
        }
    } else code = "UNKNOWN_COMMAND";
    cJSON *reply = envelope("reply");
    cJSON_AddNumberToObject(reply, "id", valid_id ? request_id : 0);
    cJSON_AddBoolToObject(reply, "accepted", equal(code, "OK"));
    cJSON_AddStringToObject(reply, "code", code);
    cJSON_AddStringToObject(reply, "command", command ? command : "");
    cJSON_AddItemToObject(reply, "status", status_body(now_us, 1));
    transmit(reply);
    cJSON_Delete(request);
}

void leg_visualization_app_initialize(void)
{
    selected_leg = LEG_FL;
    last_display_us = 0;
    session = esp_random();
    servo_configuration_prepare(&installed_servos);
    communication_initialize(VISUALIZATION_UART_BAUD);
    servo_feedback_initialize(&ROBOT_FEEDBACK_SETTINGS, &installed_servos);
}

void leg_visualization_app_update(void)
{
    communication_update();
    servo_feedback_update(clock_us());
    if (!communication_can_send()) return; //Sampling continues while the UART queue drains.
    uint64_t now_us = clock_us();
    char line[COMMUNICATION_RX_CAPACITY];
    int received = communication_get_line(line, sizeof(line));
    if (received) { handle_request(line, received < 0, now_us); return; }
    if (now_us - last_display_us < VISUALIZATION_DISPLAY_PERIOD_US) return;
    cJSON *message = envelope("status");
    cJSON_AddItemToObject(message, "status", status_body(now_us, 0));
    transmit(message);
    last_display_us = now_us;
}
