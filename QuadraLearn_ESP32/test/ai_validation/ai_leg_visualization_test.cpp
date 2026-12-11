/*
 * AI VALIDATION ONLY: production bench/Feedback/FK with fake ADC and UART.
 * Check selected-leg messages, freshness, failures and non-blocking acquisition.
 * Optional fixture output lets the Python test consume real C++ JSON.
 * This cannot verify physical feedback, pin wiring or actual execution timing.
 */
#include "Arduino.h"
#include "hardware_settings.h"
#include "robot_geometry.h"
#include "forward_kinematics.h"
#include "communication.h"
#include "internal/feedback_adc.h"
#include "cJSON.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

AiSerial Serial;
uint64_t ai_now_us = 100;
static uint64_t held_time;
static double voltages[4][3];
static int failed[4][3], reads, checks;
extern void setup(void);
extern void loop(void);
static void check(int ok, const char *why) { checks++; if (!ok) { fprintf(stderr,"FAIL: %s\n",why); exit(1); } }
static int equal(const char *a, const char *b) { return a && strcmp(a,b) == 0; }
void feedback_adc_reset(void) { reads = 0; }
FeedbackProblem feedback_adc_configure(int, const FeedbackSettings *) { return FEEDBACK_PROBLEM_NONE; }
int feedback_adc_read(int pin, double *V, uint64_t *at)
{
    reads++;
    for (int l=0;l<4;l++) for (int j=0;j<3;j++) if (ROBOT_FEEDBACK_SETTINGS.gpio[l][j] == pin) {
        if (failed[l][j]) return 0;
        *V = voltages[l][j]; *at = held_time ? held_time : ai_now_us; return 1;
    }
    return 0;
}
static void pump(unsigned int steps)
{
    for (unsigned int i=0;i<steps;i++) {
        ai_now_us += 100;
        int before = reads;
        loop();
        if (reads > before + 1) { check(0, "bench must take at most one ADC reading per call"); }
    }
}
static cJSON *request(int id, const char *command, const char *params="{}", const char *module="leg_visualization")
{
    //Finish any previous partial UART line before clearing the test's received bytes.
    while (!communication_can_send()) communication_update();
    Serial.output.clear();
    char line[512];
    snprintf(line,sizeof(line),"{\"version\":1,\"type\":\"request\",\"id\":%d,\"module\":\"%s\",\"command\":\"%s\",\"params\":%s}\n", id,module,command,params);
    Serial.input += line;
    pump(200);
    cJSON *reply = NULL;
    size_t offset=0, end;
    while ((end=Serial.output.find('\n',offset)) != std::string::npos) {
        std::string json=Serial.output.substr(offset,end-offset); offset=end+1;
        check(json.size() < COMMUNICATION_TX_CAPACITY, "every message fits the transport buffer");
        cJSON *m=cJSON_Parse(json.c_str());
        check(m != NULL, "message is complete JSON");
        cJSON *number=cJSON_GetObjectItem(m,"id");
        if (number && number->valuedouble==id) { cJSON_Delete(reply); reply=m; } else cJSON_Delete(m);
    }
    check(reply != NULL, "request receives a correlated reply");
    return reply;
}
static cJSON *status(cJSON *m) { return cJSON_GetObjectItem(m,"status"); }
static const char *code(cJSON *m) { return cJSON_GetStringValue(cJSON_GetObjectItem(status(m),"code")); }
static int live(cJSON *m) { return cJSON_IsTrue(cJSON_GetObjectItem(status(m),"live")); }
static void set_nominal_voltages(void)
{
    ServoConfiguration config;
    servo_configuration_prepare(&config);
    for (int l=0;l<4;l++) for (int j=0;j<3;j++) {
        double a;
        const ServoJointConfiguration *s=&config.joint[l][j];
        check(servo_angle_from_joint(&s->mapping,ROBOT_CAD_CHECK_POSE.model_angles.q_rad[l][j],&a)==JOINT_MAPPING_OK,
            "CAD check pose converts to a physical test angle");
        int found=0;
        for (unsigned int i=1;i<s->feedback.point_count;i++) {
            const ServoCalibrationPoint *p=&s->feedback.points[i-1], *n=&s->feedback.points[i];
            if (a < p->servo_angle_deg || a > n->servo_angle_deg) continue;
            voltages[l][j]=p->feedback_V+(a-p->servo_angle_deg)/(n->servo_angle_deg-p->servo_angle_deg)*(n->feedback_V-p->feedback_V);
            found=1; break;
        }
        check(found,"nominal test angle lies inside its table");
    }
}
int main(int argc, char **argv)
{
    set_nominal_voltages();
    setup();
    check(reads == 0, "setup does not acquire a whole averaging window");
    cJSON *r=request(1,"get_status");
    check(!live(r) && equal(code(r),"UNAVAILABLE"), "warm-up must not fabricate a live leg"); cJSON_Delete(r);
    pump(1200);
    const char *legs[]={"FL","FR","RL","RR"};
    for (int l=0;l<4;l++) {
        char params[30]; snprintf(params,sizeof(params),"{\"leg\":\"%s\"}",legs[l]);
        r=request(10+l,"select_leg",params);
        check(live(r) && equal(cJSON_GetStringValue(cJSON_GetObjectItem(status(r),"leg")),legs[l]), "each leg can be selected and reconstructed");
        cJSON *points=cJSON_GetObjectItem(status(r),"points_B_m");
        cJSON *foot=cJSON_GetObjectItem(points,"F");
        for (int i=0;i<3;i++) check(fabs(cJSON_GetArrayItem(foot,i)->valuedouble-ROBOT_CAD_CHECK_POSE.foot_center_B_m[l][i])<1e-8,
            "live full pipeline matches independent CAD foot point");
        check(!cJSON_IsTrue(cJSON_GetObjectItem(cJSON_GetObjectItem(status(r),"settings"),"pwm_available")), "bench explicitly reports no PWM");
        if (l==1 && argc>1) {
            char *json=cJSON_PrintUnformatted(r);
            FILE *f=fopen(argv[1],"wb"); check(f!=NULL,"can save the optional PC fixture");
            fputs(json,f); fclose(f); cJSON_free(json);
        }
        cJSON_Delete(r);
    }
    r=request(20,"select_leg","{\"leg\":\"FR\"}"); cJSON_Delete(r);
    failed[0][0]=1; pump(200);
    r=request(21,"get_status"); check(live(r),"a failed FL reading does not block the selected FR leg"); cJSON_Delete(r);
    failed[1][2]=1; pump(200);
    r=request(22,"get_status");
    check(!live(r) && equal(code(r),"READ_ERROR"),"selected failed joint marks the view invalid");
    check(cJSON_IsNull(cJSON_GetObjectItem(status(r),"points_B_m")),"invalid view sends no fake geometry");
    check(cJSON_GetObjectItem(status(r),"affected_joint")->valueint==2,"failure identifies the knee"); cJSON_Delete(r);
    failed[1][2]=0; pump(1000);
    r=request(23,"get_status"); check(live(r),"selected leg recovers after a new full window"); cJSON_Delete(r);

    held_time=ai_now_us; pump(4000);
    r=request(24,"get_status");
    check(!live(r) && equal(code(r),"STALE_FEEDBACK"),"snapshot getter cannot make old timestamps fresh"); cJSON_Delete(r);
    held_time=0; pump(1000);
    r=request(25,"select_leg","{\"leg\":\"bad\"}");
    check(!cJSON_IsTrue(cJSON_GetObjectItem(r,"accepted")) && equal(cJSON_GetStringValue(cJSON_GetObjectItem(r,"code")),"INVALID_LEG"),
        "unknown leg is rejected without changing selection"); cJSON_Delete(r);
    r=request(26,"disable_pwm");
    check(equal(cJSON_GetStringValue(cJSON_GetObjectItem(r,"code")),"UNKNOWN_COMMAND"),"there are no PWM commands in this bench"); cJSON_Delete(r);
    r=request(27,"get_status","{}","calibration");
    check(equal(cJSON_GetStringValue(cJSON_GetObjectItem(r,"code")),"VISUALIZATION_MODULE_ONLY"),"calibration requests are not interpreted by this app"); cJSON_Delete(r);

    //Runtime offsets use the same path as future output; capture data stay raw.
    failed[0][0]=0; pump(1200);
    r=request(30,"select_leg","{\"leg\":\"FL\"}");
    double old_q=cJSON_GetArrayItem(cJSON_GetObjectItem(status(r),"q_rad"),1)->valuedouble;
    double session=cJSON_GetObjectItem(r,"session")->valuedouble;cJSON_Delete(r);
    char change[200];snprintf(change,sizeof(change),"{\"session\":%.0f,\"feedback_V\":0.05,\"pwm_us\":20}",session);
    r=request(31,"set_s14_offsets",change);
    check(cJSON_IsTrue(cJSON_GetObjectItem(r,"accepted")) && live(r),"offset update returns a current reconstructed leg");
    cJSON *offsets=cJSON_GetObjectItem(status(r),"s14_offsets");
    check(fabs(cJSON_GetObjectItem(offsets,"feedback_V")->valuedouble-0.05)<1e-12,"active voltage offset is reported");
    check(fabs(cJSON_GetObjectItem(offsets,"raw_voltage_V")->valuedouble-voltages[0][1])<1e-12,"raw voltage is not changed by offset");
    check(fabs(cJSON_GetArrayItem(cJSON_GetObjectItem(status(r),"q_rad"),1)->valuedouble-old_q)>1e-5,"shared conversion reaches FK immediately");cJSON_Delete(r);
    snprintf(change,sizeof(change),"{\"session\":%.0f,\"feedback_V\":0.2,\"pwm_us\":20}",session);
    r=request(32,"set_s14_offsets",change);
    check(!cJSON_IsTrue(cJSON_GetObjectItem(r,"accepted")),"invalid offset is rejected");
    offsets=cJSON_GetObjectItem(status(r),"s14_offsets");
    check(fabs(cJSON_GetObjectItem(offsets,"feedback_V")->valuedouble-0.05)<1e-12,"rejected update preserves accepted offset");cJSON_Delete(r);
    snprintf(change,sizeof(change),"{\"session\":%.0f,\"feedback_V\":0,\"pwm_us\":0}",session);
    r=request(33,"set_s14_offsets",change);
    check(cJSON_IsTrue(cJSON_GetObjectItem(r,"accepted")),"offsets reset explicitly");
    check(fabs(cJSON_GetArrayItem(cJSON_GetObjectItem(status(r),"q_rad"),1)->valuedouble-old_q)<1e-8,"reset restores original FK angles");cJSON_Delete(r);
    Serial.capacity=0;
    int before=reads; pump(2000);
    check(reads > before + 100,"UART backpressure does not stop Feedback acquisition");
    puts("PASS: live JSON, all legs, failures, timestamps, recovery and UART backpressure.");
    printf("AI HOST PASS: %d visualization checks. No hardware, upload or PWM.\n",checks);
    return 0;
}
