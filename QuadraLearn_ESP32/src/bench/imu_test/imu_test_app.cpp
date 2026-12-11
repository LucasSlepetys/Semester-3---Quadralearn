/*
 * IMU bench: shared acquisition, explicit sensor calibration and PC JSON messages.
 * Optionally samples all twelve feedback channels to check combined timing.
 * Calibration saves require review and a sensor acknowledgement; no PWM or locomotion.
 */
#include "imu_test_app.h"
#include "imu_test_settings.h"
#include "hardware_settings.h"
#include "communication.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "cJSON.h"
#include <math.h>
#include <string.h>

static const char *MODULE="imu_test";
static ServoConfiguration installed_servos;
static int feedback_enabled;
static uint32_t session;
static uint64_t last_display_us, last_loop_us, max_loop_gap_us, max_feedback_update_us;
static uint64_t last_feedback_sample_us[LEG_COUNT][JOINT_COUNT];
static uint64_t max_feedback_sample_gap_us;

static uint64_t clock_us(void) { return (uint64_t)esp_timer_get_time(); }
static int equal(const char *a,const char *b) { return a && strcmp(a,b)==0; }
static const char *field(const cJSON *o,const char *key)
{ return cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o,key)); }
static const char *state_name(ImuState state)
{
    switch(state) {
        case IMU_BOOT_WAIT:return "BOOT_WAIT"; case IMU_RESET_SENDING:return "RESET_SENDING";
        case IMU_RESET_WAIT:return "RESET_WAIT"; case IMU_IDENTIFYING:return "IDENTIFYING";
        case IMU_CONFIGURING_CALIBRATION:return "CONFIGURING_CALIBRATION";
        case IMU_CONFIGURING_GAME:return "CONFIGURING_GAME"; case IMU_CONFIGURING_GYRO:return "CONFIGURING_GYRO";
        case IMU_WAITING_REPORTS:return "WAITING_REPORTS"; case IMU_STREAMING:return "STREAMING";
        case IMU_RETRY_WAIT:return "RETRY_WAIT"; case IMU_SETUP_ERROR:return "SETUP_ERROR";
        default:return "NOT_INITIALIZED";
    }
}
static const char *problem_name(ImuProblem p)
{
    switch(p) {
        case IMU_PROBLEM_SETTINGS:return "INVALID_SETTINGS"; case IMU_PROBLEM_UART_SETUP:return "UART_SETUP_FAILED";
        case IMU_PROBLEM_PACKET:return "INVALID_PACKET"; case IMU_PROBLEM_PACKET_TIMEOUT:return "PARTIAL_PACKET_TIMEOUT";
        case IMU_PROBLEM_RX_OVERFLOW:return "UART_RECEPTION_ERROR"; case IMU_PROBLEM_RESPONSE_TIMEOUT:return "SETUP_TIMEOUT";
        case IMU_PROBLEM_MISSING_REPORT:return "MISSING_REPORT"; case IMU_PROBLEM_SENSOR_RESET:return "SENSOR_RESET";
        case IMU_PROBLEM_QUATERNION:return "INVALID_QUATERNION"; case IMU_PROBLEM_TIMESTAMP:return "INVALID_TIMESTAMP";
        case IMU_PROBLEM_SEQUENCE:return "PACKET_SEQUENCE_GAP"; case IMU_PROBLEM_UNSUPPORTED_REPORT:return "UNSUPPORTED_REPORT";
        case IMU_PROBLEM_CALIBRATION:return "CALIBRATION_COMMAND_FAILED";
        default:return "NONE";
    }
}
static const char *quality_name(MeasurementQuality q)
{
    switch(q) {
        case MEASUREMENT_VALID:return "VALID"; case MEASUREMENT_INVALID_VALUE:return "INVALID_VALUE";
        case MEASUREMENT_READ_ERROR:return "READ_ERROR"; case MEASUREMENT_CONVERSION_ERROR:return "CONVERSION_ERROR";
        default:return "UNAVAILABLE";
    }
}
static cJSON *vector(const double *v,int count)
{
    cJSON *a=cJSON_CreateArray();
    for(int i=0;i<count;i++) cJSON_AddItemToArray(a,isfinite(v[i])?cJSON_CreateNumber(round(v[i]*1e6)/1e6):cJSON_CreateNull());
    return a;
}
static void number(cJSON *o,const char *key,uint64_t value)
{ cJSON_AddNumberToObject(o,key,(double)value); }

static const char *calibration_action(ImuCalibrationAction a)
{
    switch(a) {
        case IMU_CAL_CONFIGURE:return "CONFIGURE"; case IMU_CAL_READ:return "READ";
        case IMU_CAL_SAVE:return "SAVE"; default:return "NONE";
    }
}
static const char *calibration_result(ImuCalibrationResult r)
{
    switch(r) {
        case IMU_CAL_PENDING:return "PENDING"; case IMU_CAL_SUCCEEDED:return "SUCCEEDED";
        case IMU_CAL_SENSOR_ERROR:return "SENSOR_ERROR"; case IMU_CAL_SETTINGS_MISMATCH:return "SETTINGS_MISMATCH";
        case IMU_CAL_TIMED_OUT:return "TIMED_OUT"; case IMU_CAL_INTERRUPTED:return "INTERRUPTED";
        default:return "IDLE";
    }
}
static const char *request_result(ImuCalibrationRequestResult r)
{
    switch(r) {
        case IMU_REQUEST_QUEUED:return "QUEUED"; case IMU_REQUEST_BUSY:return "IMU_BUSY";
        case IMU_REQUEST_NOT_READY:return "IMU_NOT_READY"; default:return "INVALID_CALIBRATION_SETTINGS";
    }
}
static void add_calibration_flags(cJSON *o,const char *name,const ImuCalibrationConfig *c)
{
    cJSON *j=cJSON_AddObjectToObject(o,name);
    cJSON_AddBoolToObject(j,"accelerometer",c->accelerometer);
    cJSON_AddBoolToObject(j,"gyroscope",c->gyroscope);
    cJSON_AddBoolToObject(j,"magnetometer",c->magnetometer);
    cJSON_AddBoolToObject(j,"planar_accelerometer",c->planar_accelerometer);
    cJSON_AddBoolToObject(j,"on_table_gyroscope",c->on_table_gyroscope);
}

//Control results are separate from physical accuracy and from the PC's verification record.
static void add_calibration(cJSON *o)
{
    ImuCalibrationSnapshot s; imu_get_calibration_snapshot(&s);
    cJSON *j=cJSON_AddObjectToObject(o,"calibration");
    cJSON_AddStringToObject(j,"action",calibration_action(s.action));
    cJSON_AddStringToObject(j,"result",calibration_result(s.result));
    number(j,"operation_id",s.operation_id); number(j,"reference_epoch",s.reference_epoch);
    number(j,"started_at_us",s.started_at_us); number(j,"completed_at_us",s.completed_at_us);
    cJSON_AddNumberToObject(j,"sensor_status",s.sensor_status);
    cJSON_AddBoolToObject(j,"settings_known",s.settings_known);
    add_calibration_flags(j,"settings",&s.settings);
    add_calibration_flags(j,"requested_profile",&ROBOT_IMU_SETTINGS.calibration);
}
static void add_stream(cJSON *o,const char *key,const ImuStreamDiagnostic *s,uint64_t now_us)
{
    cJSON *j=cJSON_AddObjectToObject(o,key);
    cJSON_AddStringToObject(j,"quality",quality_name(s->quality));
    number(j,"accuracy",s->accuracy); number(j,"count",s->count);
    number(j,"sampled_at_us",s->sampled_at_us); number(j,"received_at_us",s->received_at_us);
    cJSON_AddNumberToObject(j,"report_offset_us",(double)s->report_offset_us);
    number(j,"gap_us",s->last_gap_us); number(j,"max_gap_us",s->max_gap_us);
    cJSON_AddBoolToObject(j,"fresh",s->quality==MEASUREMENT_VALID && s->sampled_at_us<=now_us &&
                         now_us-s->sampled_at_us<=IMU_TEST_FRESHNESS_US);
}

//Build a display record from shared snapshots; this never performs sensor acquisition.
static cJSON *status_body(uint64_t now_us)
{
    ImuSnapshot s; ImuDiagnosticSnapshot d;
    imu_get_snapshot(&s); imu_get_diagnostics(&d);
    cJSON *o=cJSON_CreateObject();
    number(o,"now_us",now_us); cJSON_AddStringToObject(o,"state",state_name(d.state));
    cJSON_AddStringToObject(o,"problem",problem_name(d.problem));
    cJSON_AddStringToObject(o,"last_problem",problem_name(d.last_problem));
    number(o,"problem_count",d.problem_count); number(o,"reference_epoch",d.reference_epoch);
    number(o,"reset_count",d.reset_count); number(o,"recovery_count",d.recovery_count);
    cJSON_AddBoolToObject(o,"mounting_verified",d.mounting_verified);
    cJSON_AddBoolToObject(o,"pwm_available",0);
    add_calibration(o);
    cJSON_AddItemToObject(o,"sensor_rpy_rad",vector(d.sensor_rpy_rad,3));
    cJSON_AddItemToObject(o,"sensor_gyro_rad_s",vector(d.sensor_gyro_rad_s,3));
    cJSON_AddItemToObject(o,"quaternion_WI",vector(d.quaternion_WI,4));
    double rpy[3]={s.roll.value_rad,s.pitch.value_rad,s.yaw.value_rad};
    cJSON_AddItemToObject(o,"body_rpy_rad",vector(rpy,3));
    cJSON_AddItemToObject(o,"body_gyro_rad_s",vector(s.gyro.xyz_rad_s,3));
    cJSON_AddStringToObject(o,"body_orientation_quality",quality_name(s.roll.quality));
    cJSON_AddStringToObject(o,"body_gyro_quality",quality_name(s.gyro.quality));
    //Drawing bounds come from the same geometry used by the robot.
    cJSON *chassis=cJSON_AddObjectToObject(o,"chassis");
    cJSON_AddBoolToObject(chassis,"verified",ROBOT_GEOMETRY.chassis.verified);
    cJSON_AddItemToObject(chassis,"min_B_m",vector(ROBOT_GEOMETRY.chassis.min_B_m,3));
    cJSON_AddItemToObject(chassis,"max_B_m",vector(ROBOT_GEOMETRY.chassis.max_B_m,3));
    add_stream(o,"orientation",&d.orientation,now_us); add_stream(o,"gyro",&d.gyro,now_us);
    cJSON *timing=cJSON_AddObjectToObject(o,"timing");
    number(timing,"last_update_us",d.last_update_us); number(timing,"max_update_us",d.max_update_us);
    number(timing,"max_service_gap_us",d.max_service_gap_us); number(timing,"max_loop_gap_us",max_loop_gap_us);
    number(timing,"rx_pending",d.rx_pending_bytes); number(timing,"max_rx_pending",d.max_rx_pending_bytes);
    number(timing,"max_feedback_update_us",max_feedback_update_us);
    number(timing,"max_feedback_sample_gap_us",max_feedback_sample_gap_us);
    cJSON *counts=cJSON_AddObjectToObject(o,"counts");
    number(counts,"packets",d.packets); number(counts,"malformed",d.malformed_packets);
    number(counts,"packet_timeouts",d.packet_timeouts); number(counts,"sequence_gaps",d.sequence_gaps);
    number(counts,"duplicates",d.duplicate_packets); number(counts,"uart_errors",d.uart_errors);
    number(counts,"unsupported_reports",d.unsupported_reports);
    number(counts,"rx_bytes",d.rx_bytes); number(counts,"tx_bytes",d.tx_bytes);
    number(o,"device_part_number",d.device_part_number);
    cJSON_AddBoolToObject(o,"feedback_enabled",feedback_enabled);
    FeedbackDiagnosticSnapshot fb; servo_feedback_get_diagnostics(&fb);
    unsigned int voltage_valid=0;
    for(int l=0;l<LEG_COUNT;l++) for(int j=0;j<JOINT_COUNT;j++)
        if(fb.joint[l][j].voltage_quality==MEASUREMENT_VALID) voltage_valid++;
    number(o,"feedback_valid_channels",feedback_enabled?voltage_valid:0);
    cJSON *config=cJSON_AddObjectToObject(o,"settings");
    number(config,"display_period_us",IMU_TEST_DISPLAY_PERIOD_US);
    number(config,"stream_timeout_us",IMU_TEST_STREAM_TIMEOUT_US);
    number(config,"freshness_us",IMU_TEST_FRESHNESS_US);
    number(config,"orientation_period_us",ROBOT_IMU_SETTINGS.orientation_period_us);
    number(config,"gyro_period_us",ROBOT_IMU_SETTINGS.gyro_period_us);
    number(config,"configured_orientation_period_us",d.orientation_interval_us);
    number(config,"configured_gyro_period_us",d.gyro_interval_us);
    number(config,"rx_buffer_bytes",ROBOT_IMU_SETTINGS.rx_buffer_bytes);
    number(config,"feedback_period_us",ROBOT_FEEDBACK_SETTINGS.sample_period_us);
    number(config,"calibration_timeout_us",ROBOT_IMU_SETTINGS.calibration_timeout_us);
    number(config,"save_timeout_us",ROBOT_IMU_SETTINGS.save_timeout_us);
    return o;
}
static cJSON *envelope(const char *type)
{
    cJSON *o=cJSON_CreateObject();
    number(o,"version",1); cJSON_AddStringToObject(o,"type",type);
    cJSON_AddStringToObject(o,"module",MODULE); number(o,"session",session);
    return o;
}
static void transmit(cJSON *o)
{
    char *line=cJSON_PrintUnformatted(o);
    if(line) { communication_queue_line(line); cJSON_free(line); }
    cJSON_Delete(o);
}

//Calibration requests are queued once; the status stream carries their eventual results.
static void handle_request(const char *line,int oversized,uint64_t now_us)
{
    cJSON *request=oversized?NULL:cJSON_Parse(line);
    cJSON *id=cJSON_GetObjectItemCaseSensitive(request,"id");
    int valid_id=cJSON_IsNumber(id) && isfinite(id->valuedouble) && id->valuedouble>=1 &&
        id->valuedouble<=2147483647 && floor(id->valuedouble)==id->valuedouble;
    cJSON *version=cJSON_GetObjectItemCaseSensitive(request,"version");
    cJSON *params=cJSON_GetObjectItemCaseSensitive(request,"params");
    const char *code="INVALID_REQUEST";
    if(oversized) code="REQUEST_TOO_LARGE";
    else if(cJSON_IsObject(request) && valid_id && cJSON_IsNumber(version) && version->valuedouble==1 &&
            equal(field(request,"type"),"request") && equal(field(request,"module"),MODULE) && cJSON_IsObject(params)) {
        const char *command=field(request,"command");
        if(equal(command,"get_status")) code="OK";
        else if(equal(command,"set_feedback_test")) {
            cJSON *enable=cJSON_GetObjectItemCaseSensitive(params,"enabled");
            if(cJSON_IsBool(enable)) {
                feedback_enabled=cJSON_IsTrue(enable); code="OK";
                if(feedback_enabled) {
                    servo_feedback_initialize(&ROBOT_FEEDBACK_SETTINGS,&installed_servos);
                    memset(last_feedback_sample_us,0,sizeof(last_feedback_sample_us));
                    max_feedback_sample_gap_us=0;
                }
            }
        } else if(equal(command,"read_calibration")) {
            code=request_result(imu_read_calibration(NULL));
        } else if(equal(command,"configure_calibration")) {
            code=request_result(imu_configure_calibration(&ROBOT_IMU_SETTINGS.calibration,NULL));
        } else if(equal(command,"save_calibration")) {
            cJSON *reviewed=cJSON_GetObjectItemCaseSensitive(params,"reviewed");
            code=cJSON_IsTrue(reviewed) ? request_result(imu_save_calibration(NULL)) : "PHYSICAL_REVIEW_REQUIRED";
        } else code="UNKNOWN_COMMAND";
    }
    cJSON *reply=envelope("reply");
    number(reply,"id",valid_id?(uint64_t)id->valuedouble:0);
    cJSON_AddBoolToObject(reply,"accepted",equal(code,"OK") || equal(code,"QUEUED")); cJSON_AddStringToObject(reply,"code",code);
    cJSON_AddItemToObject(reply,"status",status_body(now_us)); transmit(reply); cJSON_Delete(request);
}

//Initialize independent services; IMU setup continues later without waiting here.
void imu_test_app_initialize(void)
{
    session=esp_random(); feedback_enabled=IMU_TEST_FEEDBACK_AT_START;
    last_display_us=last_loop_us=max_loop_gap_us=max_feedback_update_us=max_feedback_sample_gap_us=0;
    memset(last_feedback_sample_us,0,sizeof(last_feedback_sample_us));
    servo_configuration_prepare(&installed_servos);
    communication_initialize(IMU_TEST_UART_BAUD);
    servo_feedback_initialize(&ROBOT_FEEDBACK_SETTINGS,&installed_servos);
    imu_initialize(&ROBOT_IMU_SETTINGS,&ROBOT_GEOMETRY.imu_mount);
}

//Keep acquisition running even when the PC is disconnected or its TX queue is busy.
void imu_test_app_update(void)
{
    uint64_t now_us=clock_us();
    if(last_loop_us && now_us-last_loop_us>max_loop_gap_us) max_loop_gap_us=now_us-last_loop_us;
    last_loop_us=now_us;
    imu_update(now_us);
    if(feedback_enabled) {
        uint64_t before_us=clock_us(); servo_feedback_update(before_us);
        uint64_t duration=clock_us()-before_us;
        if(duration>max_feedback_update_us) max_feedback_update_us=duration;
        FeedbackDiagnosticSnapshot fb; servo_feedback_get_diagnostics(&fb);
        for(int l=0;l<LEG_COUNT;l++) for(int j=0;j<JOINT_COUNT;j++) {
            uint64_t t=fb.joint[l][j].newest_sample_at_us, old=last_feedback_sample_us[l][j];
            if(t>old) {
                if(old && t-old>max_feedback_sample_gap_us) max_feedback_sample_gap_us=t-old;
                last_feedback_sample_us[l][j]=t;
            }
        }
    }
    communication_update();
    if(!communication_can_send()) return;
    now_us=clock_us(); char line[COMMUNICATION_RX_CAPACITY];
    int received=communication_get_line(line,sizeof(line));
    if(received) { handle_request(line,received<0,now_us); return; }
    if(now_us-last_display_us<IMU_TEST_DISPLAY_PERIOD_US) return;
    cJSON *message=envelope("status");
    cJSON_AddItemToObject(message,"status",status_body(now_us)); transmit(message); last_display_us=now_us;
}
