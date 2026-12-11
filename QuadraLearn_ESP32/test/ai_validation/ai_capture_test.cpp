/* AI VALIDATION ONLY: synthetic readings, no hardware or PWM.
 * Check frozen capture, atomic three-joint accept, failures, IDs and persistence.
 * Firmware integration checks the real loop/JSON/Feedback with mock ADC and UART.
 * Passing these checks does not establish real voltages, noise or board timing.
 */
#include "Arduino.h"
#include "endpoint_capture.h"
#include "bench_settings.h"
#include "hardware_settings.h"
#include "communication.h"
#include "internal/feedback_adc.h"
#include "cJSON.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

AiSerial Serial;
uint64_t ai_now_us = 100;
static double ai_voltage = 1.5;
static int checks;
static void check(int ok, const char *why) { checks++; if (!ok) { fprintf(stderr,"FAIL: %s\n",why); exit(1); } }
static int eq(const char *a, const char *b) { return a && strcmp(a,b) == 0; }
void feedback_adc_reset(void) {}
FeedbackProblem feedback_adc_configure(int, const FeedbackSettings *) { return FEEDBACK_PROBLEM_NONE; }
int feedback_adc_read(int, double *v, uint64_t *at) { *v = ai_voltage; *at = ai_now_us; return 1; }
extern void setup(void);
extern void loop(void);

static FeedbackDiagnosticSnapshot fresh(uint64_t oldest, uint64_t newest)
{
    FeedbackDiagnosticSnapshot d = {};
    for (int l=0;l<4;l++) for (int j=0;j<3;j++) {
        FeedbackJointDiagnostic *s=&d.joint[l][j];
        s->setup_problem = s->problem = FEEDBACK_PROBLEM_MAPPING_MISSING;
        s->samples_collected=s->samples_required=8;
        s->oldest_sample_at_us=oldest; s->newest_sample_at_us=newest;
        s->mean_voltage_V=1.5 + j*0.1; s->min_voltage_V=s->mean_voltage_V-0.01; s->max_voltage_V=s->mean_voltage_V+0.01;
        s->servo_angle_deg=80+j;
        s->voltage_quality=s->servo_angle_quality=MEASUREMENT_VALID;
    }
    return d;
}
static unsigned int start(void)
{
    check(eq(endpoint_capture_request(LEG_FR,CAPTURE_HOME,1000000),"OK"),"request HOME");
    return endpoint_capture_preview()->preview_id;
}
static void reset(void)
{
    //An empty test fixture stays empty even after real endpoints have been captured.
    InstalledJointEndpoints empty[LEG_COUNT][JOINT_COUNT] = {};
    endpoint_capture_initialize(&ROBOT_SERVO_CONFIGURATION,empty);
}
static void capture_tests(void)
{
    reset();
    for (int l=0;l<4;l++) for (int j=0;j<3;j++)
        check(!endpoint_capture_records()[l][j].home.recorded && isnan(endpoint_capture_records()[l][j].home.voltage_V),"unknown stays unknown");
    check(eq(endpoint_capture_request(LEG_NONE,CAPTURE_HOME,0),"INVALID_SELECTION"),"invalid leg cannot index an array");
    unsigned int id=start();
    check(eq(endpoint_capture_request(LEG_FL,CAPTURE_OTHER,1000000),"PREVIEW_ALREADY_ACTIVE"),"busy preview is preserved");
    FeedbackDiagnosticSnapshot d=fresh(999999,1070000);
    endpoint_capture_update(&d,1080000,100000,2000000);
    check(endpoint_capture_preview()->state==CAPTURE_WAITING,"old window cannot be captured");
    d=fresh(1000001,1070000);
    d.joint[LEG_FL][0].problem=FEEDBACK_PROBLEM_ADC_READ;
    endpoint_capture_update(&d,1080000,100000,2000000);
    check(endpoint_capture_preview()->state==CAPTURE_READY,"other-leg failure and pending q mapping do not block FR");
    d.joint[LEG_FR][0].mean_voltage_V=2.0;
    endpoint_capture_update(&d,9000000,100000,2000000);
    check(endpoint_capture_preview()->joint[0].mean_voltage_V==1.5,"preview frozen and no Accept timeout");
    check(eq(endpoint_capture_accept(id+1),"PREVIEW_ID_MISMATCH"),"wrong preview cannot be accepted");
    check(!endpoint_capture_records()[LEG_FR][0].home.recorded,"wrong ID leaves accepted records alone");
    check(eq(endpoint_capture_accept(id),"OK"),"accept ready preview");
    for (int j=0;j<3;j++) check(endpoint_capture_records()[LEG_FR][j].home.voltage_V==1.5+j*0.1,"all three exact frozen means saved");
    check(!endpoint_capture_records()[LEG_FR][0].other.recorded && !endpoint_capture_records()[LEG_FL][0].home.recorded,"only selected endpoint/leg changed");
    check(eq(endpoint_capture_accept(id),"NO_READY_PREVIEW"),"duplicate accept rejected");
    unsigned int id2=start();
    check(id2!=id,"each preview gets a new ID");
    check(eq(endpoint_capture_discard(id2),"OK"),"cancel waiting preview");
    check(endpoint_capture_records()[LEG_FR][0].home.voltage_V==1.5,"discard preserves accepted value");
    start(); d=fresh(1000001,1070000); d.joint[LEG_FR][1].samples_collected=7;
    endpoint_capture_update(&d,1080000,100000,2000000);
    check(endpoint_capture_preview()->state==CAPTURE_WAITING,"all windows must be full");
    endpoint_capture_update(&d,3000000,100000,2000000);
    check(eq(endpoint_capture_preview()->code,"PREVIEW_TIMEOUT"),"missing window times out");
    start(); d=fresh(2999990,3000000);
    endpoint_capture_update(&d,3000000,100000,2000000);
    check(endpoint_capture_preview()->state==CAPTURE_FAILED,"late data cannot bypass maximum wait");
    start(); d=fresh(1000001,1070000);
    endpoint_capture_update(&d,1170001,100000,2000000);
    check(endpoint_capture_preview()->state==CAPTURE_WAITING,"stale newest sample cannot be captured");
    endpoint_capture_discard(endpoint_capture_preview()->preview_id);
    start(); d=fresh(1000001,1070000); d.joint[LEG_FR][2].problem=FEEDBACK_PROBLEM_ADC_READ;
    endpoint_capture_update(&d,1080000,100000,2000000);
    check(eq(endpoint_capture_preview()->code,"ADC_READING_FAILED") && endpoint_capture_preview()->affected_joint==JOINT_KNEE_PITCH,"ADC failure reports selected joint");
    start(); d=fresh(1000001,1070000); d.joint[LEG_FR][1].servo_angle_quality=MEASUREMENT_CONVERSION_ERROR;
    endpoint_capture_update(&d,1080000,100000,2000000);
    check(eq(endpoint_capture_preview()->code,"VOLTAGE_OR_ANGLE_INVALID"),"no capture outside calibration");
    start(); endpoint_capture_update(&d,999999,100000,2000000);
    check(eq(endpoint_capture_preview()->code,"CLOCK_RESTARTED"),"clock cannot go backwards");
    InstalledJointEndpoints stored[4][3] = {};
    for (int l=0;l<4;l++) for (int j=0;j<3;j++)
        stored[l][j].servo_id=ROBOT_SERVO_CONFIGURATION.joint[l][j].servo_id;
    stored[0][0].home={1,1.5}; stored[0][1].home={1,99}; stored[0][2].servo_id="wrong"; stored[0][2].home={1,1.5};
    endpoint_capture_initialize(&ROBOT_SERVO_CONFIGURATION,stored);
    check(endpoint_capture_records()[0][0].home.recorded,"matching installed record loads");
    check(endpoint_capture_ignored_stored_records()==2,"bad voltage and mismatched servo identity reported");
    check(!endpoint_capture_records()[0][1].home.recorded && !endpoint_capture_records()[0][2].home.recorded,"invalid stored records stay unknown");
}

static void pump(unsigned int steps) { for (unsigned int i=0;i<steps;i++) { ai_now_us+=100; loop(); } }
static cJSON *find_reply(unsigned int id)
{
    cJSON *found=NULL;
    size_t offset=0, end;
    while ((end=Serial.output.find('\n',offset))!=std::string::npos) {
        std::string line=Serial.output.substr(offset,end-offset); offset=end+1;
        check(line.size()<COMMUNICATION_TX_CAPACITY,"all messages fit UART TX buffer");
        cJSON *m=cJSON_Parse(line.c_str());
        check(m!=NULL,"each emitted line is JSON");
        cJSON *v=cJSON_GetObjectItem(m,"id");
        if (v && v->valuedouble==id) { cJSON_Delete(found); found=m; }
        else cJSON_Delete(m);
    }
    check(found!=NULL,"request reply received");
    return found;
}
static cJSON *request(unsigned int id,const char *command,const char *params="{}")
{
    char text[400];
    snprintf(text,sizeof(text),"{\"version\":1,\"type\":\"request\",\"module\":\"calibration\",\"id\":%u,\"command\":\"%s\",\"params\":%s}\n",id,command,params);
    Serial.input+=text; Serial.output.clear(); pump(1200); return find_reply(id);
}
static void integration_tests(const char *fixture_path)
{
    setup(); pump(1200);
    check(Serial.baud==BENCH_UART_BAUD,"bench UART baud");
    cJSON *m=request(1,"get_status");
    check(cJSON_IsTrue(cJSON_GetObjectItem(m,"accepted")),"get_status accepted");
    cJSON *s=cJSON_GetObjectItem(m,"status");
    check(cJSON_GetArraySize(cJSON_GetObjectItem(s,"records"))==4,"status includes all four leg records");
    check(cJSON_IsFalse(cJSON_GetObjectItem(cJSON_GetObjectItem(s,"settings"),"pwm_available")),"feedback application has no PWM");
    cJSON_Delete(m);
    m=request(2,"preview","{\"leg\":\"FL\",\"endpoint\":\"HOME\"}"); cJSON_Delete(m);
    pump(2000);
    check(endpoint_capture_preview()->state==CAPTURE_READY,"real Feedback loop builds fresh preview");
    double frozen=endpoint_capture_preview()->joint[0].mean_voltage_V;
    ai_voltage=1.8; pump(2000);
    check(endpoint_capture_preview()->joint[0].mean_voltage_V==frozen,"later ADC changes do not replace preview");
    m=request(3,"get_status");
    if (fixture_path) {
        FILE *f=fopen(fixture_path,"wb"); check(f!=NULL,"open synthetic UI fixture");
        char *json=cJSON_PrintUnformatted(m); fputs(json,f); fclose(f); cJSON_free(json);
    }
    cJSON_Delete(m);
    unsigned int id=endpoint_capture_preview()->preview_id;
    char params[60]; snprintf(params,sizeof(params),"{\"preview_id\":%u}",id);
    m=request(4,"accept",params); check(cJSON_IsTrue(cJSON_GetObjectItem(m,"accepted")),"accept request succeeds"); cJSON_Delete(m);
    for(int j=0;j<3;j++) check(endpoint_capture_records()[0][j].home.voltage_V==frozen,"accept saves frozen whole leg from real loop");
    m=request(5,"select_leg","{\"leg\":\"RR\"}"); check(cJSON_IsTrue(cJSON_GetObjectItem(m,"accepted")),"can select another leg after accept"); cJSON_Delete(m);
    m=request(6,"start"); check(!cJSON_IsTrue(cJSON_GetObjectItem(m,"accepted")),"walking commands rejected by feedback bench"); cJSON_Delete(m);
    //A stalled UART returns immediately while the ADC continues sampling.
    FeedbackDiagnosticSnapshot before,after; servo_feedback_get_diagnostics(&before);
    Serial.capacity=0; pump(3000); servo_feedback_get_diagnostics(&after);
    check(after.joint[0][0].newest_sample_at_us>before.joint[0][0].newest_sample_at_us,"full UART cannot block sampling");
    Serial.capacity=64; pump(2000);
    //RX overflow is consumed as one invalid line; next request still succeeds.
    Serial.input=std::string(900,'x')+"\n"; pump(1000);
    m=request(7,"get_status"); check(cJSON_IsTrue(cJSON_GetObjectItem(m,"accepted")),"RX overflow recovers on next complete request"); cJSON_Delete(m);
}

int main(int argc,char **argv)
{
    capture_tests(); integration_tests(argc>1 ? argv[1] : NULL);
    printf("AI HOST PASS: %d capture / JSON / scheduling checks. No robot connected.\n",checks);
    return 0;
}
