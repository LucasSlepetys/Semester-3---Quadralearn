/*
 * Endpoint-capture application: sample, preview / accept, then report to the PC.
 * bench/main.cpp selects this application and calls its initialize/update functions.
 * Shared Feedback also calculates q; this capture UI still uses only voltage/a.
 * Capture and timing are bench-only. No ServoOutput, PWM or walking calls exist here.
 * Diagram: 10 capture flow; 11 files, sampling settings and timing checks.
 */
#include <Arduino.h>
#include "endpoint_capture_app.h"
#include "cJSON.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "communication.h"
#include "hardware_settings.h"
#include "servo_calibration.h"
#include "endpoint_capture.h"
#include "bench_settings.h"
#include "bench_timing.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static const char *leg_names[] = {"FL", "FR", "RL", "RR"};
static const char *state_names[] = {"IDLE", "WAITING", "READY", "FAILED"};
static const char *problem_names[] = {
    "NONE", "NOT_INITIALIZED", "INVALID_SETTINGS", "PIN_UNCONFIGURED", "INVALID_PIN", "DUPLICATE_PIN",
    "ADC_SETUP", "CALIBRATION_MISSING", "CALIBRATION_INVALID", "MAPPING_MISSING", "WARMING_UP",
    "ADC_READ", "INVALID_SAMPLE", "OUTSIDE_CALIBRATION", "MAPPING_CONVERSION"
};
static FeedbackDiagnosticSnapshot readings;
static ServoConfiguration installed_servos; //Lives as long as Feedback uses it.
static LegId selected_leg = LEG_FL;
static uint32_t session;
static uint64_t last_live_us;
static unsigned int reported_preview_id;
static CaptureState reported_preview_state = CAPTURE_IDLE;

static uint64_t clock_us(void) { return (uint64_t)esp_timer_get_time(); }
static int equal(const char *a, const char *b) { return a != NULL && strcmp(a, b) == 0; }
static const char *string_field(const cJSON *o, const char *key) { return cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o,key)); }
static void number(cJSON *o, const char *key, double value)
{
    if (isfinite(value)) cJSON_AddNumberToObject(o,key,value);
    else cJSON_AddNullToObject(o,key);
}
static void rounded(cJSON *o, const char *key, double value, double scale)
{
    number(o,key,isfinite(value) ? round(value * scale) / scale : NAN);
}
static const char *problem_name(FeedbackProblem problem)
{
    return problem >= FEEDBACK_PROBLEM_NONE && problem <= FEEDBACK_PROBLEM_MAPPING_CONVERSION ? problem_names[problem] : "UNKNOWN";
}
static cJSON *envelope(const char *type)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o,"version",1);
    cJSON_AddStringToObject(o,"type",type);
    cJSON_AddStringToObject(o,"module","calibration");
    cJSON_AddNumberToObject(o,"session",session);
    return o;
}

static void transmit(cJSON *o)
{
    static char line[COMMUNICATION_TX_CAPACITY];
    if (o && cJSON_PrintPreallocated(o,line,sizeof(line)-1,0)) communication_queue_line(line);
    else communication_queue_line("{\"version\":1,\"type\":\"status\",\"module\":\"calibration\",\"status\":{\"error\":\"MESSAGE_ENCODING_FAILED\"}}");
    cJSON_Delete(o);
}

static void add_samples(cJSON *o, const FeedbackJointDiagnostic data[JOINT_COUNT], LegId leg, int live)
{
    cJSON *list = cJSON_AddArrayToObject(o,"joints");
    const BenchTiming *timing = bench_timing_get();
    for (int joint = 0; joint < JOINT_COUNT; joint++) {
        const FeedbackJointDiagnostic *d = &data[joint];
        cJSON *item = cJSON_CreateObject();
        cJSON_AddItemToArray(list,item);
        cJSON_AddNumberToObject(item,"joint",joint);
        cJSON_AddStringToObject(item,"servo",ROBOT_SERVO_CONFIGURATION.joint[leg][joint].servo_id);
        cJSON_AddNumberToObject(item,"gpio",ROBOT_FEEDBACK_SETTINGS.gpio[leg][joint]);
        rounded(item,"V",d->mean_voltage_V,10000);
        rounded(item,"min",d->min_voltage_V,10000);
        rounded(item,"max",d->max_voltage_V,10000);
        rounded(item,"a",d->servo_angle_deg,1000);
        cJSON_AddBoolToObject(item,"voltage_valid",d->voltage_quality == MEASUREMENT_VALID);
        cJSON_AddBoolToObject(item,"angle_valid",d->servo_angle_quality == MEASUREMENT_VALID);
        cJSON_AddStringToObject(item,"problem",problem_name(d->problem));
        cJSON_AddNumberToObject(item,"n",d->samples_collected);
        cJSON_AddNumberToObject(item,"oldest_us",(double)d->oldest_sample_at_us);
        cJSON_AddNumberToObject(item,"newest_us",(double)d->newest_sample_at_us);
        if (live) {
            cJSON_AddNumberToObject(item,"interval_us",(double)timing->interval_us[leg][joint]);
            cJSON_AddNumberToObject(item,"max_interval_us",(double)timing->max_interval_us[leg][joint]);
        }
    }
}

static void add_capture(cJSON *o, int include_frozen)
{
    const EndpointPreview *p = endpoint_capture_preview();
    cJSON *capture = cJSON_AddObjectToObject(o,"capture");
    cJSON_AddStringToObject(capture,"state",state_names[p->state]);
    cJSON_AddNumberToObject(capture,"preview_id",p->preview_id);
    cJSON_AddStringToObject(capture,"code",p->code);
    cJSON_AddNumberToObject(capture,"affected_joint",p->affected_joint);
    if (p->leg != LEG_NONE) cJSON_AddStringToObject(capture,"leg",leg_names[p->leg]);
    cJSON_AddStringToObject(capture,"endpoint",p->endpoint == CAPTURE_HOME ? "HOME" : "OTHER");
    if (include_frozen && p->state == CAPTURE_READY) add_samples(capture,p->joint,p->leg,0);
}

static void add_endpoint(cJSON *item, const char *name, const InstalledEndpoint *p, const ServoCalibration *cal)
{
    if (!p->recorded) { cJSON_AddNullToObject(item,name); return; }
    cJSON *o = cJSON_AddObjectToObject(item,name);
    cJSON_AddNumberToObject(o,"V",p->voltage_V); //Export the full mean, not the rounded live display.
    double a = NAN;
    servo_angle_from_feedback(cal,p->voltage_V,&a);
    number(o,"a",a);
}
static void add_records(cJSON *o)
{
    cJSON *legs = cJSON_AddArrayToObject(o,"records");
    const InstalledJointEndpoints (*records)[JOINT_COUNT] = endpoint_capture_records();
    for (int leg = 0; leg < LEG_COUNT; leg++) {
        cJSON *l = cJSON_CreateObject();
        cJSON_AddItemToArray(legs,l);
        cJSON_AddStringToObject(l,"leg",leg_names[leg]);
        cJSON *joints = cJSON_AddArrayToObject(l,"joints");
        for (int joint = 0; joint < JOINT_COUNT; joint++) {
            cJSON *j = cJSON_CreateObject();
            cJSON_AddItemToArray(joints,j);
            cJSON_AddNumberToObject(j,"joint",joint);
            cJSON_AddStringToObject(j,"servo",records[leg][joint].servo_id);
            const ServoCalibration *cal = &ROBOT_SERVO_CONFIGURATION.joint[leg][joint].feedback;
            add_endpoint(j,"home",&records[leg][joint].home,cal);
            add_endpoint(j,"other",&records[leg][joint].other,cal);
        }
    }
}
static void add_settings(cJSON *o)
{
    cJSON *s = cJSON_AddObjectToObject(o,"settings");
    cJSON_AddNumberToObject(s,"adc_bits",ROBOT_FEEDBACK_SETTINGS.adc_resolution_bits);
    const double db[] = {NAN, 0, 2.5, 6, 12};
    int attenuation = ROBOT_FEEDBACK_SETTINGS.adc_attenuation;
    number(s,"attenuation_db",attenuation >= 1 && attenuation <= 4 ? db[attenuation] : NAN);
    cJSON_AddNumberToObject(s,"sample_period_us",(double)ROBOT_FEEDBACK_SETTINGS.sample_period_us);
    cJSON_AddNumberToObject(s,"average_count",ROBOT_FEEDBACK_SETTINGS.average_count);
    cJSON_AddNumberToObject(s,"capture_max_age_us",BENCH_CAPTURE_MAX_AGE_US);
    cJSON_AddNumberToObject(s,"preview_timeout_us",BENCH_PREVIEW_TIMEOUT_US);
    cJSON_AddNumberToObject(s,"live_period_us",BENCH_LIVE_PERIOD_US);
    cJSON_AddNumberToObject(s,"ignored_stored_endpoints",endpoint_capture_ignored_stored_records());
    cJSON_AddBoolToObject(s,"pwm_available",0);
}

static cJSON *status_body(int include_frozen, int include_live)
{
    cJSON *s = cJSON_CreateObject();
    cJSON_AddNumberToObject(s,"now_us",(double)clock_us());
    cJSON_AddStringToObject(s,"leg",leg_names[selected_leg]);
    add_capture(s,include_frozen);
    if (include_live) {
        add_samples(s,readings.joint[selected_leg],selected_leg,1);
        const BenchTiming *t = bench_timing_get();
        cJSON *timing = cJSON_AddObjectToObject(s,"timing");
        rounded(timing,"sample_mean_us",t->sampled_update_mean_us,10);
        cJSON_AddNumberToObject(timing,"update_max_us",(double)t->update_max_us);
        rounded(timing,"samples_per_s",t->successful_samples_per_s,10);
    }
    return s;
}

static int unsigned_field(const cJSON *o, const char *name, unsigned int *out)
{
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(o,name);
    if (!cJSON_IsNumber(v) || !isfinite(v->valuedouble) || v->valuedouble < 1 ||
        v->valuedouble > 2147483647.0 || floor(v->valuedouble) != v->valuedouble) return 0;
    *out = (unsigned int)v->valuedouble;
    return 1;
}
static LegId leg_field(const cJSON *params)
{
    const char *name = string_field(params,"leg");
    for (int i = 0; i < LEG_COUNT; i++) if (equal(name,leg_names[i])) return (LegId)i;
    return LEG_NONE;
}

static void handle_request(const char *line, int too_long)
{
    const char *parse_end = NULL;
    cJSON *request = too_long ? NULL : cJSON_ParseWithOpts(line,&parse_end,1);
    unsigned int id = 0;
    const char *code = "INVALID_REQUEST";
    int accepted = 0, records_needed = 0, settings_needed = 0;
    const cJSON *params = cJSON_GetObjectItemCaseSensitive(request,"params");
    const cJSON *version = cJSON_GetObjectItemCaseSensitive(request,"version");
    const char *command = string_field(request,"command");
    unsigned_field(request,"id",&id);
    if (too_long) code = "REQUEST_TOO_LONG";
    else if (!cJSON_IsObject(request) || !cJSON_IsNumber(version) || version->valuedouble != 1 || !id ||
             !equal(string_field(request,"type"),"request") || !cJSON_IsObject(params)) code = "INVALID_REQUEST";
    else if (!equal(string_field(request,"module"),"calibration")) code = "BENCH_MODULE_ONLY";
    else if (equal(command,"get_status")) { code = "OK"; settings_needed = records_needed = 1; }
    else if (equal(command,"get_records")) { code = "OK"; records_needed = 1; }
    else if (equal(command,"select_leg")) {
        LegId leg = leg_field(params);
        CaptureState state = endpoint_capture_preview()->state;
        if (leg == LEG_NONE) code = "INVALID_LEG";
        else if (state == CAPTURE_WAITING || state == CAPTURE_READY) code = "DISCARD_PREVIEW_FIRST";
        else { selected_leg = leg; code = "OK"; }
    } else if (equal(command,"preview")) {
        const char *endpoint = string_field(params,"endpoint");
        LegId leg = leg_field(params);
        if (leg != selected_leg) code = "SELECT_LEG_FIRST";
        else if (!equal(endpoint,"HOME") && !equal(endpoint,"OTHER")) code = "INVALID_ENDPOINT";
        else code = endpoint_capture_request(leg,equal(endpoint,"HOME") ? CAPTURE_HOME : CAPTURE_OTHER,clock_us());
    } else if (equal(command,"accept") || equal(command,"discard")) {
        unsigned int preview_id;
        if (!unsigned_field(params,"preview_id",&preview_id)) code = "INVALID_PREVIEW_ID";
        else if (equal(command,"accept")) {
            code = endpoint_capture_accept(preview_id);
            records_needed = equal(code,"OK");
        } else code = endpoint_capture_discard(preview_id);
    } else code = "UNKNOWN_COMMAND";
    accepted = equal(code,"OK");
    cJSON *reply = envelope("reply");
    cJSON_AddNumberToObject(reply,"id",id);
    cJSON_AddBoolToObject(reply,"accepted",accepted);
    cJSON_AddStringToObject(reply,"code",code);
    cJSON *s = status_body(1,0);
    if (settings_needed) add_settings(s);
    if (records_needed) add_records(s);
    cJSON_AddItemToObject(reply,"status",s);
    transmit(reply);
    cJSON_Delete(request);
}

void endpoint_capture_app_initialize(void)
{
    session = esp_random();
    communication_initialize(BENCH_UART_BAUD);
    servo_configuration_prepare(&installed_servos); //Saved endpoints + CAD references.
    servo_feedback_initialize(&ROBOT_FEEDBACK_SETTINGS,&installed_servos);
    endpoint_capture_initialize(&installed_servos,ROBOT_INSTALLED_ENDPOINTS);
}

void endpoint_capture_app_update(void)
{
    communication_update();
    uint64_t begin = clock_us();
    servo_feedback_update(begin);
    uint64_t end = clock_us();
    servo_feedback_get_diagnostics(&readings);
    bench_timing_observe(begin,end,&readings);
    endpoint_capture_update(&readings,end,BENCH_CAPTURE_MAX_AGE_US,BENCH_PREVIEW_TIMEOUT_US);

    if (!communication_can_send()) return; //Continue sampling next pass; never wait for UART space.
    char line[COMMUNICATION_RX_CAPACITY];
    int received = communication_get_line(line,sizeof(line));
    if (received) { handle_request(line,received < 0); return; }

    const EndpointPreview *p = endpoint_capture_preview();
    int changed = p->preview_id != reported_preview_id || p->state != reported_preview_state;
    uint64_t now = clock_us();
    if (changed || now - last_live_us >= BENCH_LIVE_PERIOD_US) {
        cJSON *message = envelope("status");
        //A ready event sends the frozen preview once; periodic telemetry stays small.
        cJSON_AddItemToObject(message,"status",status_body(changed,!(changed && p->state == CAPTURE_READY)));
        transmit(message);
        reported_preview_id = p->preview_id;
        reported_preview_state = p->state;
        last_live_us = now;
    }
}
