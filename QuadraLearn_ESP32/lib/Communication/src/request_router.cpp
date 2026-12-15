/*
 * Production routing for the normal robot application, shared by PC and Pi.
 * One complete request is parsed once; adapters call the corresponding public API.
 * Replies are retained ahead of periodic status. No wait for motion or UART flush.
 * Heartbeat health is data: the application notifies Locomotion of a lost controller.
 */
#include "request_router.h"
#include "communication.h"
#include "internal/locomotion_protocol.h"
#include "internal/sensor_protocol.h"
#include "protocol_reply.h"
#include "locomotion_settings.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "internal/odometry_protocol.h"
#include "internal/luna_protocol.h"

static const CommunicationSettings *config;
static ControlLinkSnapshot link;
static const LocomotionConfig *locomotion_config;
static char pending_reply[COMMUNICATION_TX_CAPACITY];
static int reply_pending;
static uint64_t last_status_us;
static const RequestRouterExtension *extension;

static int same(const char *a, const char *b) { return a && strcmp(a, b) == 0; }
static const char *string(const cJSON *o, const char *key)
{
    return cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o, key));
}
static int unique_keys(const cJSON *o)
{
    for (const cJSON *a = o->child; a; a = a->next)
        for (const cJSON *b = a->next; b; b = b->next)
            if (same(a->string, b->string))
                return 0;
    return 1;
}
static int request_id(const cJSON *o, uint32_t *id)
{
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(o, "id");
    if (!cJSON_IsNumber(v) || !isfinite(v->valuedouble) || v->valuedouble < 0 || v->valuedouble > 4294967295.0 || floor(v->valuedouble) != v->valuedouble)
        return 0;
    *id = (uint32_t)v->valuedouble;
    return 1;
}
static cJSON *basic_reply(int has_id, uint32_t id, const char *module, int accepted, const char *code)
{
    return protocol_reply_create(has_id, id, module, accepted, code);
}
static void retain_reply(cJSON *message, int has_id, uint32_t id, const char *module)
{
    int ok = message && cJSON_PrintPreallocated(message, pending_reply, sizeof(pending_reply) - 1, 0);
    cJSON_Delete(message);
    if (!ok)
    {
        cJSON *error = basic_reply(has_id, id, module, 0, "COMM_REPLY_ENCODING_FAILED");
        ok = error && cJSON_PrintPreallocated(error, pending_reply, sizeof(pending_reply) - 1, 0);
        cJSON_Delete(error);
    }
    reply_pending = ok;
}
static void error_reply(int has_id, uint32_t id, const char *module, const char *code)
{
    retain_reply(basic_reply(has_id, id, module, 0, code), has_id, id, module);
}

// System info advertises timing; no duplicate hidden heartbeat settings in Python.
static cJSON *system_reply(uint32_t id, const char *command)
{
    cJSON *o = basic_reply(1, id, "system", 1, "COMM_OK");
    if (same(command, "get_info"))
    {
        cJSON *info = cJSON_AddObjectToObject(o, "info");
        cJSON_AddStringToObject(info, "application", extension ? extension->application : "robot_preparation");
        cJSON_AddStringToObject(info, "stage", "crawl_and_trot");
        cJSON_AddBoolToObject(info, "grounded_posture_available", 1);
        cJSON_AddNumberToObject(info, "baud_rate", config->baud_rate);
        cJSON_AddNumberToObject(info, "heartbeat_interval_us", (double)config->heartbeat_interval_us);
        cJSON_AddNumberToObject(info, "heartbeat_timeout_us", (double)config->heartbeat_timeout_us);
        cJSON_AddNumberToObject(info, "status_period_us", (double)config->status_period_us);
        cJSON_AddStringToObject(info, "heartbeat_module", "system");
        cJSON_AddStringToObject(info, "heartbeat_command", "heartbeat");
        cJSON_AddBoolToObject(info, "walking_available", 1);
        cJSON_AddBoolToObject(info, "imu_correction_available", 1);
        const char *reads[] = {"feedback/get_snapshot", "imu/get_snapshot", "kinematics/get_foot_positions", "odometry/get_snapshot", "luna/get_snapshot"};
        cJSON_AddItemToObject(info, "read_services", cJSON_CreateStringArray(reads, 5));
        if (locomotion_config)
        {
            const TrotSettings *t = &locomotion_config->trot;
            cJSON *trot = cJSON_AddObjectToObject(info, "trot_settings");
            cJSON_AddNumberToObject(trot, "forward_m_s", t->forward_m_s);
            cJSON_AddNumberToObject(trot, "yaw_rad_s", t->yaw_rad_s);
            cJSON_AddNumberToObject(trot, "initial_percent", t->initial_percent);
            const CrawlSettings *c = &locomotion_config->crawl;
            const SupportShiftSettings *support = &locomotion_config->support;
            cJSON *walk = cJSON_AddObjectToObject(info, "crawl_settings");
            const char *crawl_keys[] = {"cycle_s", "default_forward_m_s", "default_yaw_rate_rad_s", "max_stride_m",
                                        "max_cycle_yaw_rad", "velocity_ramp_m_s2", "yaw_ramp_rad_s2", "minimum_motion_s", "shift_hold_s",
                                        "body_yaw_speed_rad_s", "nominal_tolerance_m"};
            const double crawl_values[] = {c->cycle_s, c->default_forward_m_s, c->default_yaw_rate_rad_s, c->max_stride_m,
                                           c->max_cycle_yaw_rad, c->velocity_ramp_m_s2, c->yaw_ramp_rad_s2, support->minimum_motion_s, support->shift_hold_s,
                                           c->body_yaw_speed_rad_s, c->nominal_tolerance_m};
            for (unsigned k = 0; k < sizeof(crawl_values) / sizeof(*crawl_values); k++)
                cJSON_AddNumberToObject(walk, crawl_keys[k], crawl_values[k]);
            cJSON_AddNumberToObject(walk, "lookahead_intervals", c->lookahead_intervals);
            cJSON_AddNumberToObject(walk, "support_margin_m", support->margin_m);
            cJSON_AddNumberToObject(walk, "max_joint_speed_rad_s", locomotion_config->max_joint_speed_rad_s);
            cJSON_AddNumberToObject(walk, "lookahead_points_per_update", c->lookahead_points_per_update);
            cJSON_AddNumberToObject(walk, "com_allowance_m", locomotion_config->support.com_allowance_m);
            cJSON_AddNumberToObject(walk, "swing_lift_m", support->swing_lift_m);
            cJSON_AddNumberToObject(walk, "shift_speed_m_s", locomotion_config->support.shift_speed_m_s);
            cJSON_AddNumberToObject(walk, "foot_speed_m_s", locomotion_config->support.foot_speed_m_s);
            const AttitudeCorrectionSettings *s = &locomotion_config->attitude;
            cJSON *a = cJSON_AddObjectToObject(info, "attitude_settings");
            cJSON_AddBoolToObject(a, "enabled", s->enabled);
            cJSON_AddNumberToObject(a, "max_imu_age_us", (double)s->max_imu_age_us);
            cJSON_AddNumberToObject(a, "control_period_us", (double)locomotion_config->control_period_us);
            cJSON_AddNumberToObject(a, "max_joint_speed_rad_s", locomotion_config->max_joint_speed_rad_s);
            const char *keys[] = {"kp", "kd_s", "ki_per_s", "max_correction_rad", "max_rate_rad_s", "max_integral_rad"};
            const double *values[] = {s->kp, s->kd_s, s->ki_per_s, s->max_correction_rad, s->max_rate_rad_s, s->max_integral_rad};
            for (int n = 0; n < 6; n++)
                cJSON_AddItemToObject(a, keys[n], cJSON_CreateDoubleArray(values[n], 2));
        }
        if (extension && extension->add_info)
            extension->add_info(info);
    }
    return o;
}

static void dispatch(const char *line, uint64_t now_us)
{
    const char *end = NULL;
    cJSON *message = cJSON_ParseWithOpts(line, &end, 1);
    if (!cJSON_IsObject(message))
    {
        cJSON_Delete(message);
        error_reply(0, 0, "system", "COMM_BAD_JSON");
        return;
    }
    uint32_t id = 0;
    int unique = unique_keys(message), has_id = unique && request_id(message, &id);
    const char *module = string(message, "module"), *command = string(message, "command");
    const char *reply_module = module && strlen(module) <= 32 ? module : "system";
    const cJSON *version = cJSON_GetObjectItemCaseSensitive(message, "version");
    const cJSON *params = cJSON_GetObjectItemCaseSensitive(message, "params");
    const char *error = NULL;
    if (!unique || cJSON_GetArraySize(message) != 6 || !has_id || !same(string(message, "type"), "request") || !module || strlen(module) > 32 || !command || strlen(command) > 40 || !cJSON_IsNumber(version) || !cJSON_IsObject(params) || !unique_keys(params))
        error = "COMM_BAD_REQUEST";
    else if (version->valuedouble != 1)
        error = "COMM_UNSUPPORTED_VERSION";
    if (error)
        error_reply(has_id, id, reply_module, error);
    else if (same(module, "system"))
    {
        if (cJSON_GetArraySize(params) != 0)
            error_reply(1, id, module, "COMM_BAD_PARAMS");
        else if (!same(command, "get_info") && !same(command, "heartbeat"))
            error_reply(1, id, module, "COMM_UNKNOWN_COMMAND");
        else
        {
            if (same(command, "heartbeat"))
            {
                link.heartbeat_seen = link.healthy = true;
                link.last_heartbeat_at_us = now_us;
            }
            retain_reply(system_reply(id, command), 1, id, module);
        }
    }
    else if (same(module, "locomotion"))
    {
        RequestContext request = {id, now_us};
        RequestResult result = {};
        int include_status = 0;
        static LocomotionStatus state;
        locomotion_get_status(&state);
        int needs_link = (same(command, "prepare") && cJSON_GetArraySize(params) == 0) || (same(command, "set_posture") && state.floor_confirmed) || same(command, "start") || (same(command, "stop") && state.state == STATE_FAULT_HOLD);
        if (needs_link && !link.healthy)
        {
            result.request_id = id;
            result.code = LOCO_CONTROL_LINK_LOST;
            result.leg = LEG_NONE;
            result.joint = JOINT_NONE;
        }
        else
            error = locomotion_protocol_handle(command, params, &request, &result, &include_status);
        if (error)
            error_reply(1, id, module, error);
        else
        {
            cJSON *o = locomotion_protocol_write_reply(&result, include_status);
            if (include_status && extension && extension->add_status)
                extension->add_status(cJSON_GetObjectItemCaseSensitive(o, "status"));
            retain_reply(o, 1, id, module);
        }
    }
    else if (same(module, "feedback") || same(module, "imu") || same(module, "kinematics"))
    {
        cJSON *data = NULL;
        error = sensor_protocol_handle(module, command, params, now_us, &data);
        cJSON *o = basic_reply(1, id, module, error == NULL, error ? error : "COMM_OK");
        if (data && !cJSON_AddItemToObject(o, "data", data))
        {
            cJSON_Delete(data);
            cJSON_Delete(o);
            o = NULL;
        }
        retain_reply(o, 1, id, module);
    }
    else if (same(module, "odometry"))
    {
        cJSON *data = NULL;
        error = odometry_protocol_handle(command, params, now_us, &data);
        cJSON *o = basic_reply(1, id, module, error == NULL, error ? error : "COMM_OK");
        if (data && !cJSON_AddItemToObject(o, "data", data))
        {
            cJSON_Delete(data);
            cJSON_Delete(o);
            o = NULL;
        }
        retain_reply(o, 1, id, module);
    }
    else if (same(module, "luna"))
    {
        cJSON *data = NULL;
        error = luna_protocol_handle(command, params, now_us, &data);
        cJSON *o = basic_reply(1, id, module, error == NULL, error ? error : "COMM_OK");
        if (data && !cJSON_AddItemToObject(o, "data", data))
        {
            cJSON_Delete(data);
            cJSON_Delete(o);
            o = NULL;
        }
        retain_reply(o, 1, id, module);
    }
    else
    {
        // Add future production modules here; keep trial-only routes in extension.
        cJSON *o = extension && extension->handle ? extension->handle(module, command, params, id, now_us, link.healthy) : NULL;
        if (o)
            retain_reply(o, 1, id, module);
        else
            error_reply(1, id, module, "COMM_UNKNOWN_MODULE");
    }
    cJSON_Delete(message);
}

void request_router_initialize(const CommunicationSettings *settings, const LocomotionConfig *locomotion_settings)
{
    config = settings;
    locomotion_config = locomotion_settings;
    if (!config || !config->heartbeat_interval_us || config->heartbeat_timeout_us <= config->heartbeat_interval_us || !config->status_period_us)
        config = NULL;
    memset(&link, 0, sizeof(link));
    reply_pending = 0;
    last_status_us = 0;
    extension = NULL;
}

void request_router_update(uint64_t now_us)
{
    if (!config)
        return;
    if (link.healthy && (now_us < link.last_heartbeat_at_us || now_us - link.last_heartbeat_at_us > config->heartbeat_timeout_us))
    {
        link.healthy = false;
        link.loss_count++;
    }
    if (reply_pending && communication_can_send() && communication_queue_line(pending_reply))
        reply_pending = 0;
    if (!reply_pending)
    {
        char line[COMMUNICATION_RX_CAPACITY];
        int received = communication_get_line(line, sizeof(line));
        if (received > 0)
            dispatch(line, now_us);
        else if (received < 0)
            error_reply(0, 0, "system", "COMM_LINE_TOO_LONG");
    }
    if (reply_pending)
    {
        if (communication_can_send() && communication_queue_line(pending_reply))
            reply_pending = 0;
        return;
    }
    if (!communication_can_send() || now_us - last_status_us < config->status_period_us)
        return;
    cJSON *o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "version", 1);
    cJSON_AddStringToObject(o, "type", "status");
    cJSON_AddStringToObject(o, "module", "locomotion");
    cJSON *state = locomotion_protocol_write_status();
    if (extension && extension->add_status)
        extension->add_status(state);
    cJSON_AddItemToObject(o, "status", state);
    int ok = cJSON_PrintPreallocated(o, pending_reply, sizeof(pending_reply) - 1, 0);
    cJSON_Delete(o);
    if (ok)
        communication_queue_line(pending_reply);
    last_status_us = now_us;
}

void request_router_get_link_snapshot(ControlLinkSnapshot *out)
{
    if (out)
        *out = link;
}
void request_router_set_extension(const RequestRouterExtension *value) { extension = value; }
