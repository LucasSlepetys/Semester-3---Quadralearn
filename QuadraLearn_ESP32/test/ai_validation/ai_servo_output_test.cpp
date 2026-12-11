/*
 * AI VALIDATION ONLY: optional software tests, no board or serial port accessed.
 * Real calibration, output, feedback and bench code run against fake GPIO/UART/ADC.
 * The pulse model catches clipped shutdowns and shared-timer interference.
 * Passing this does not establish real wiring, physical direction or servo motion.
 */
#include "servo_output.h"
#include "installed_endpoints.h"
#include "robot_geometry.h"
#include "hardware_settings.h"
#include "internal/feedback_adc.h"
#include "servo_test/servo_test_app.h"
#include "servo_test/servo_test_settings.h"
#include "Arduino.h"
#include "driver/mcpwm.h"
#include "driver/gpio.h"
#include "soc/mcpwm_struct.h"
#include "esp_rom_gpio.h"
#include "soc/gpio_sig_map.h"
#include "cJSON.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

static int checks;
#define CHECK(x) do { checks++; if(!(x)) { std::fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); std::exit(1); } } while(0)
uint64_t ai_now_us=1000000;
AiSerial Serial;
mcpwm_dev_t MCPWM0,MCPWM1;
static uint64_t origin[6],rise_at[12];
static unsigned int pulse[12],shadow[12];
static int initialized_timer[6],attached[12],high[12],latch[64],timer_calls[6];
static int writes,clipped,rises,low_calls,fail_write=-1,fail_enable=-1,fail_gpio=-1;
static ServoConfiguration installed;
static double voltage[12];
static uint32_t seq;
static const double RAD_TO_DEG=180/3.14159265358979323846;

static volatile TestGenerator *gen(int n)
{ return &(n<6 ? MCPWM0 : MCPWM1).operators[(n%6)/2].generator[n%2]; }
static void fall(int n)
{ if(high[n] && ai_now_us-rise_at[n]!=pulse[n]) clipped++; high[n]=0; }
static void advance(uint64_t amount)
{
    uint64_t end=ai_now_us+amount;
    while(ai_now_us<end) {
        uint64_t next=end;
        for(int p=0;p<6;p++) if(initialized_timer[p]) {
            uint64_t zero=ai_now_us+20000-(ai_now_us-origin[p])%20000;
            if(zero<next) next=zero;
        }
        for(int n=0;n<12;n++) if(high[n]) {
            uint64_t f=rise_at[n]+pulse[n]; if(f>ai_now_us && f<next) next=f;
        }
        ai_now_us=next;
        for(int n=0;n<12;n++) if(high[n] && ai_now_us==rise_at[n]+pulse[n]) fall(n);
        for(int p=0;p<6;p++) if(initialized_timer[p] && (ai_now_us-origin[p])%20000==0) {
            for(int n=2*p;n<2*p+2;n++) {
                pulse[n]=shadow[n];
                if(attached[n] && gen(n)->gen_utez==2) { high[n]=1;rise_at[n]=ai_now_us;rises++; }
                else fall(n);
            }
        }
    }
}
esp_err_t mcpwm_init(mcpwm_unit_t u,mcpwm_timer_t t,const mcpwm_config_t *c)
{
    int p=u*3+t;
    CHECK(c->frequency==50 && !c->cmpr_a && !c->cmpr_b);
    CHECK(!attached[p*2] && !attached[p*2+1]);
    timer_calls[p]++; initialized_timer[p]=1; origin[p]=ai_now_us; return ESP_OK;
}
esp_err_t mcpwm_gpio_init(mcpwm_unit_t u,mcpwm_io_signals_t s,int gpio)
{ int n=u*6+s; CHECK(gpio==ROBOT_SERVO_PWM_GPIO[n/3][n%3]); attached[n]=1; return ESP_OK; }
esp_err_t mcpwm_set_signal_low(mcpwm_unit_t u,mcpwm_timer_t t,mcpwm_generator_t g)
{ int n=u*6+t*2+g; gen(n)->gen_utez=1;gen(n)->compare_action=1;low_calls++;fall(n);return ESP_OK; }
esp_err_t mcpwm_set_duty_in_us(mcpwm_unit_t u,mcpwm_timer_t t,mcpwm_generator_t g,uint32_t width)
{ int n=u*6+t*2+g;if(fail_write==n){fail_write=-1;return ESP_FAIL;} shadow[n]=width;writes++;return ESP_OK; }
esp_err_t mcpwm_set_duty_type(mcpwm_unit_t u,mcpwm_timer_t t,mcpwm_generator_t g,mcpwm_duty_type_t)
{ int n=u*6+t*2+g;if(fail_enable==n){fail_enable=-1;return ESP_FAIL;}
  CHECK(pulse[n]==shadow[n] && pulse[n]>0);gen(n)->gen_utez=2;gen(n)->compare_action=1;return ESP_OK; }
esp_err_t gpio_set_level(gpio_num_t pin,uint32_t level)
{ CHECK(!level);latch[pin]=level;return ESP_OK; }
esp_err_t gpio_set_direction(gpio_num_t pin,int)
{ if(fail_gpio==pin){fail_gpio=-1;return ESP_FAIL;} return ESP_OK; }
void esp_rom_gpio_pad_select_gpio(uint32_t) {}
void esp_rom_gpio_connect_out_signal(uint32_t pin,uint32_t source,bool inv,bool inv_en)
{
    CHECK(source==SIG_GPIO_OUT_IDX && !inv && !inv_en && !latch[pin]);
    for(int n=0;n<12;n++) if(ROBOT_SERVO_PWM_GPIO[n/3][n%3]==(int)pin) { fall(n);attached[n]=0; }
}
void feedback_adc_reset(void) {}
FeedbackProblem feedback_adc_configure(int,const FeedbackSettings*) { return FEEDBACK_PROBLEM_NONE; }
int feedback_adc_read(int gpio,double *v,uint64_t *at)
{
    for(int n=0;n<12;n++) if(ROBOT_FEEDBACK_SETTINGS.gpio[n/3][n%3]==gpio) {
        *v=voltage[n];*at=ai_now_us;return std::isfinite(*v);
    }
    return 0;
}
static void configure(void)
{
    CHECK(servo_configuration_prepare(&installed)==12);
    for(int n=0;n<12;n++) {
        const ServoJointConfiguration *c=&installed.joint[n/3][n%3];
        double a=(c->limits.servo_min_deg+c->limits.servo_max_deg)/2;
        for(unsigned i=0;i+1<c->feedback.point_count;i++) {
            const ServoCalibrationPoint *p=&c->feedback.points[i];
            if(a>=p[0].servo_angle_deg && a<=p[1].servo_angle_deg)
                voltage[n]=p[0].feedback_V+(a-p[0].servo_angle_deg)/(p[1].servo_angle_deg-p[0].servo_angle_deg)*(p[1].feedback_V-p[0].feedback_V);
        }
    }
}
static ServoOutputInstruction instruction(OutputAction action,int selected=-1)
{
    ServoOutputInstruction in={};in.action=action;in.instruction_seq=++seq;
    for(int n=0;n<12;n++) {
        in.selected[n/3][n%3]=selected<0 || selected==n;
        const ServoJointLimits *lim=&installed.joint[n/3][n%3].limits;
        in.targets.q_rad[n/3][n%3]=(lim->joint_min_rad+lim->joint_max_rad)/2;
    }
    return in;
}
static ServoOutputReport output(void)
{ ServoOutputReport r;servo_output_get_report(&r);return r; }
static void disable(void)
{
    ServoOutputInstruction in=instruction(OUTPUT_DISABLE_PWM);
    CHECK(servo_output_submit(&in,ai_now_us).code==OUTPUT_OK);
    int old_clipped=clipped,old_rises=rises;
    advance(21000);servo_output_update(ai_now_us);
    CHECK(output().progress==OUTPUT_COMPLETED && clipped==old_clipped && rises==old_rises);
    for(int n=0;n<12;n++) CHECK(output().channel[n/3][n%3]==CHANNEL_DISABLED && !attached[n] && !high[n]);
}
static void enable(int selected=-1)
{
    ServoOutputInstruction in=instruction(OUTPUT_ENABLE_HOLD,selected);
    CHECK(servo_output_submit(&in,ai_now_us).code==OUTPUT_OK);
    CHECK(output().progress==OUTPUT_IN_PROGRESS);
    servo_output_update(ai_now_us);
    for(int n=0;n<12;n++) if(in.selected[n/3][n%3]) CHECK(!attached[n]);
    advance(25000);servo_output_update(ai_now_us);
    CHECK(output().progress==OUTPUT_COMPLETED);
}

static void service_tests(void)
{
    configure();
    //Calibration: every real table row and midpoint agrees with manual linear interpolation.
    for(int n=0;n<12;n++) {
        const ServoCalibration *cal=&installed.joint[n/3][n%3].feedback;
        CHECK(servo_pwm_calibration_is_valid(cal));
        for(unsigned i=0;i<cal->point_count;i++) {
            double p=-1;CHECK(servo_pulse_from_angle(cal,cal->points[i].servo_angle_deg,50,&p));
            CHECK(fabs(p-cal->points[i].pwm_duty_percent*200)<1e-8);
            if(i+1<cal->point_count) {
                CHECK(servo_pulse_from_angle(cal,(cal->points[i].servo_angle_deg+cal->points[i+1].servo_angle_deg)/2,50,&p));
                CHECK(fabs(p-(cal->points[i].pwm_duty_percent+cal->points[i+1].pwm_duty_percent)*100)<1e-8);
            }
        }
        double p=42;CHECK(!servo_pulse_from_angle(cal,-1000,50,&p) && p==42);
        CHECK(!servo_pulse_from_angle(cal,NAN,50,&p) && p==42);
        CHECK(!servo_pulse_from_angle(cal,90,0,&p) && p==42);
    }
    ServoCalibrationPoint missing[]={{0,0.2,NAN},{180,2.9,NAN}};
    ServoCalibration cal={missing,2};double a;
    CHECK(servo_calibration_is_valid(&cal) && servo_angle_from_feedback(&cal,1.55,&a));
    CHECK(!servo_pwm_calibration_is_valid(&cal)); //Feedback remains usable without output data.
    missing[0].pwm_duty_percent=10;missing[1].pwm_duty_percent=5;
    double p;CHECK(servo_pulse_from_angle(&cal,90,50,&p) && p==1500); //Decreasing curves also work.

    CHECK(servo_output_initialize(&installed,ROBOT_SERVO_PWM_GPIO).code==OUTPUT_OK);
    CHECK(writes==0); //Startup cannot send a generic centre pulse.
    ServoOutputInstruction bad=instruction(OUTPUT_ENABLE_HOLD);
    bad.targets.q_rad[3][2]=installed.joint[3][2].limits.joint_max_rad+0.01;
    CHECK(servo_output_submit(&bad,ai_now_us).code==OUTPUT_OUTSIDE_LIMITS && writes==0);
    bad.targets.q_rad[3][2]=NAN;
    CHECK(servo_output_submit(&bad,ai_now_us).code==OUTPUT_BAD_REQUEST && writes==0);
    bad=instruction(OUTPUT_ENABLE_HOLD);bad.selected[0][0]=2;
    CHECK(servo_output_submit(&bad,ai_now_us).code==OUTPUT_BAD_REQUEST);
    //All twelve wiring routes can be enabled individually; neighbours stay untouched.
    for(int n=0;n<12;n++) {enable(n);for(int k=0;k<12;k++) CHECK(attached[k]==(k==n));disable();}
    for(int p0=0;p0<6;p0++) CHECK(timer_calls[p0]==1);
    //A pending enable can be cancelled without emitting a first pulse.
    ServoOutputInstruction in=instruction(OUTPUT_ENABLE_HOLD,4);
    CHECK(servo_output_submit(&in,ai_now_us).code==OUTPUT_OK);
    ServoOutputInstruction no=instruction(OUTPUT_NO_CHANGE);
    CHECK(servo_output_submit(&no,ai_now_us).code==OUTPUT_OK && output().progress==OUTPUT_IN_PROGRESS);
    servo_output_cancel_pending_enable();advance(30000);servo_output_update(ai_now_us);
    CHECK(output().progress==OUTPUT_CANCELLED && !attached[4]);

    enable();
    ServoOutputReport before=output();int old_writes=writes;
    in=instruction(OUTPUT_SET_TARGETS,4);in.targets.q_rad[1][1]+=0.01;
    CHECK(servo_output_submit(&in,ai_now_us).code==OUTPUT_OK && writes==old_writes+1);
    for(int n=0;n<12;n++) if(n!=4) CHECK(output().commanded[n/3][n%3].q_rad==before.commanded[n/3][n%3].q_rad);
    before=output();old_writes=writes;
    in.targets.q_rad[1][1]=100;
    CHECK(servo_output_submit(&in,ai_now_us).code==OUTPUT_OUTSIDE_LIMITS && writes==old_writes);
    CHECK(output().instruction_seq==before.instruction_seq); //Rejection preserves accepted work/report.
    //A driver failure does not force any pin LOW. Unknown channels remain honestly unknown.
    in=instruction(OUTPUT_SET_TARGETS,4);fail_write=4;int old_low=low_calls;
    CHECK(servo_output_submit(&in,ai_now_us).code==OUTPUT_HARDWARE_ERROR);
    CHECK(output().channel[1][1]==CHANNEL_UNKNOWN && attached[4] && low_calls==old_low);
    CHECK(attached[5] && output().channel[1][2]==CHANNEL_ENABLED);
    CHECK(servo_output_submit(&in,ai_now_us).code==OUTPUT_HARDWARE_ERROR);
    disable();
    //Shutdown at every 100 us of the frame with staggered timers: no clipped pulse or extra rise.
    for(int phase=0;phase<20000;phase+=100) {
        enable();advance(20000-(ai_now_us-origin[0])%20000+phase);
        int c=clipped,r=rises;
        in=instruction(OUTPUT_DISABLE_PWM);
        CHECK(servo_output_submit(&in,ai_now_us).code==OUTPUT_OK);
        advance(20999);servo_output_update(ai_now_us);
        CHECK(output().progress==OUTPUT_IN_PROGRESS);
        CHECK(servo_output_submit(&in,ai_now_us).code==OUTPUT_BUSY); //No deadline reset.
        advance(1);servo_output_update(ai_now_us);
        CHECK(output().progress==OUTPUT_COMPLETED && c==clipped && r==rises);
    }
    for(int p0=0;p0<6;p0++) CHECK(timer_calls[p0]==1);
    //A partial enable failure is reported, not disguised as all enabled or silently disabled.
    in=instruction(OUTPUT_ENABLE_HOLD);fail_enable=5;
    CHECK(servo_output_submit(&in,ai_now_us).code==OUTPUT_OK);
    advance(25000);servo_output_update(ai_now_us);
    CHECK(output().progress==OUTPUT_FAILED && output().channel[1][2]==CHANNEL_UNKNOWN);
    CHECK(output().channel[1][1]==CHANNEL_ENABLED && output().channel[2][0]==CHANNEL_DISABLED);
    disable();
    enable(9);in=instruction(OUTPUT_DISABLE_PWM);fail_gpio=ROBOT_SERVO_PWM_GPIO[3][0];
    CHECK(servo_output_submit(&in,ai_now_us).code==OUTPUT_OK);
    advance(21000);servo_output_update(ai_now_us);
    CHECK(output().progress==OUTPUT_FAILED && output().channel[3][0]==CHANNEL_UNKNOWN);
    disable(); //Operator can explicitly retry a failed shutdown.
}

static void run_bench(uint64_t duration)
{ for(uint64_t i=0;i<duration;i+=1000) {advance(1000);servo_test_app_update();} }
static int request_id;
static std::vector<std::string> fixtures;
static cJSON *request(const char *command,const std::string &params="{}",uint64_t duration=140000)
{
    Serial.output.clear();int id=++request_id;
    Serial.input+="{\"version\":1,\"type\":\"request\",\"module\":\"servo_test\",\"id\":"+std::to_string(id)
        +",\"command\":\""+command+"\",\"params\":"+params+"}\n";
    run_bench(duration);
    size_t start=0;
    while(true) {
        size_t end=Serial.output.find('\n',start);if(end==std::string::npos) break;
        std::string line=Serial.output.substr(start,end-start);start=end+1;
        cJSON *reply=cJSON_Parse(line.c_str());
        cJSON *rid=cJSON_GetObjectItemCaseSensitive(reply,"id");
        if(cJSON_IsNumber(rid) && rid->valueint==id) {fixtures.push_back(line);return reply;}
        cJSON_Delete(reply);
    }
    std::fprintf(stderr,"Missing reply to %s, output bytes=%zu\n",command,Serial.output.size());std::exit(1);
}
static const char *text(cJSON *o,const char *key) {return cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o,key));}
static cJSON *status(cJSON *reply) {return cJSON_GetObjectItemCaseSensitive(reply,"status");}
static bool accepted(cJSON *reply) {return cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(reply,"accepted"));}
static std::string params(int l,int j,const char *extra="",int epoch=0)
{return "{\"session\":123456,\"control_epoch\":"+std::to_string(epoch)+",\"leg\":"+std::to_string(l)+",\"joint\":"+std::to_string(j)+extra+"}";}
static void bench_tests(const char *fixture_path)
{
    configure();Serial.capacity=128;servo_test_app_initialize();
    cJSON *r=request("enable_hold",params(1,1,",\"mode\":\"single_joint\""));
    CHECK(!accepted(r));cJSON_Delete(r); //Before the averaging window is full, enable must be refused.
    run_bench(150000);
    r=request("get_status");CHECK(accepted(r) && strcmp(text(status(r),"state"),"DISABLED")==0);cJSON_Delete(r);
    r=request("enable_hold",params(1,1,",\"mode\":\"single_joint\""));CHECK(accepted(r));cJSON_Delete(r);
    CHECK(output().channel[1][1]==CHANNEL_ENABLED && output().channel[1][0]==CHANNEL_DISABLED);
    //A bad unrelated feedback must not prevent a selected-joint test.
    voltage[0]=NAN;run_bench(120000);
    double start_q=output().commanded[1][1].q_rad;
    r=request("move_by",params(1,1,",\"delta_deg\":10"));CHECK(accepted(r));cJSON_Delete(r);
    double after=output().commanded[1][1].q_rad;
    CHECK(after>start_q && (after-start_q)*RAD_TO_DEG<2);
    r=request("move_by",params(1,1,",\"delta_deg\":10"));CHECK(!accepted(r));cJSON_Delete(r);
    r=request("hold");CHECK(accepted(r));cJSON_Delete(r);
    double held=output().commanded[1][1].q_rad;run_bench(200000);
    CHECK(output().commanded[1][1].q_rad==held);
    //After enable even the selected feedback can fail: motion is not corrected or disabled.
    voltage[4]=NAN;run_bench(150000);
    r=request("move_by",params(1,1,",\"delta_deg\":-10"));CHECK(accepted(r));cJSON_Delete(r);
    run_bench(700000);r=request("heartbeat");CHECK(accepted(r));cJSON_Delete(r);run_bench(250000);
    CHECK(fabs((output().commanded[1][1].q_rad-held)*RAD_TO_DEG+10)<1e-7 && attached[4]);
    r=request("disable_pwm");CHECK(accepted(r));cJSON_Delete(r);
    r=request("enable_hold",params(0,0,",\"mode\":\"whole_robot\""));CHECK(!accepted(r));cJSON_Delete(r);
    configure();run_bench(150000);
    r=request("enable_hold",params(3,2,",\"mode\":\"whole_robot\""));CHECK(accepted(r));cJSON_Delete(r);
    for(int n=0;n<12;n++) CHECK(attached[n]);
    ServoOutputReport before=output();
    r=request("move_by",params(3,2,",\"delta_deg\":10"));CHECK(accepted(r));cJSON_Delete(r);
    //A late loop only advances one 0.2-degree tick, not all missed time.
    double q=output().commanded[3][2].q_rad;
    advance(150000);servo_test_app_update();
    CHECK((output().commanded[3][2].q_rad-q)*RAD_TO_DEG<=0.2000001);
    for(int n=0;n<11;n++) CHECK(output().commanded[n/3][n%3].q_rad==before.commanded[n/3][n%3].q_rad);
    //PC loss: check before ramp progression, then reconnection does not resume.
    q=output().commanded[3][2].q_rad;
    advance(SERVO_TEST_PC_TIMEOUT_US+1);servo_test_app_update();
    CHECK(output().commanded[3][2].q_rad==q && attached[11]);
    r=request("get_status");CHECK(cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(status(r),"pc_paused")));
    int epoch=cJSON_GetObjectItemCaseSensitive(status(r),"control_epoch")->valueint;cJSON_Delete(r);
    run_bench(300000);CHECK(output().commanded[3][2].q_rad==q);
    r=request("move_by",params(3,2,",\"delta_deg\":-10"));CHECK(!accepted(r) && strcmp(text(r,"code"),"READ_STATUS_AGAIN")==0);cJSON_Delete(r);
    r=request("move_by",params(3,2,",\"delta_deg\":-10",epoch));CHECK(accepted(r));cJSON_Delete(r);
    r=request("hold");CHECK(accepted(r));cJSON_Delete(r);
    //Oversized steps and cleared-limit violations reject while keeping all outputs enabled.
    r=request("move_by",params(3,2,",\"delta_deg\":11",epoch));CHECK(!accepted(r));cJSON_Delete(r);
    r=request("enable_hold",params(1,1,",\"mode\":\"single_joint\"",epoch));CHECK(!accepted(r));cJSON_Delete(r);
    for(int n=0;n<12;n++) CHECK(attached[n]);
    //Urgent disable is acted on even when telemetry cannot drain to the PC.
    Serial.capacity=0;
    Serial.input="{\"version\":1,\"type\":\"request\",\"module\":\"servo_test\",\"id\":999,\"command\":\"disable_pwm\"}\n";
    run_bench(50000);
    CHECK(output().progress==OUTPUT_COMPLETED);for(int n=0;n<12;n++) CHECK(!attached[n]);
    Serial.capacity=128;run_bench(150000);
    //A connection timeout during preload must never enable a delayed first pulse.
    configure();run_bench(150000);
    std::string par=params(1,1,",\"mode\":\"single_joint\"",epoch);
    Serial.input="{\"version\":1,\"type\":\"request\",\"module\":\"servo_test\",\"id\":1000,\"command\":\"enable_hold\",\"params\":"+par+"}\n";
    run_bench(3000);CHECK(output().progress==OUTPUT_IN_PROGRESS);
    advance(SERVO_TEST_PC_TIMEOUT_US+1);servo_test_app_update();CHECK(!attached[4] && output().progress==OUTPUT_CANCELLED);
    if(fixture_path && *fixture_path) {std::ofstream f(fixture_path);for(const std::string &line:fixtures) f<<line<<"\n";}
}

static void offset_tests(void)
{
    configure();
    ServoConfiguration original=installed;
    const ServoJointConfiguration *s14=&installed.joint[0][1];
    ServoCalibrationPoint shifted[19];
    CHECK(s14->feedback.point_count==19);
    memcpy(shifted,s14->feedback.points,sizeof(shifted));
    for(unsigned i=0;i<19;i++) shifted[i].feedback_V-=0.05;
    ServoCalibration shifted_table={shifted,19};

    //Invalid adjustments are atomic: the last accepted mapping/limits remain intact.
    CHECK(servo_configuration_set_s14_offsets(&installed,NAN,0));
    CHECK(servo_configuration_set_s14_offsets(&installed,0,INFINITY));
    CHECK(servo_configuration_set_s14_offsets(&installed,0.2,0));
    CHECK(servo_configuration_set_s14_offsets(&installed,-2,0));
    CHECK(servo_configuration_set_s14_offsets(&installed,0,5000));
    CHECK(memcmp(&installed,&original,sizeof(installed))==0);
    CHECK(!servo_configuration_set_s14_offsets(&installed,0.05,20));
    for(int n=0;n<12;n++) if(n!=1)
        CHECK(memcmp(&installed.joint[n/3][n%3],&original.joint[n/3][n%3],sizeof(*s14))==0);

    //The correction agrees with actually subtracting dV from every original row.
    for(int n=0;n<=100;n++) {
        double v=0.5+2.3*n/100.0, expected,a;
        CHECK(servo_angle_from_feedback(&shifted_table,v,&expected));
        CHECK(servo_configuration_angle_from_feedback(s14,v,&a));
        CHECK(fabs(a-expected)<1e-10);
        double pulse,base;
        CHECK(servo_pulse_from_angle(&s14->feedback,a,50,&base));
        CHECK(servo_configuration_pulse_from_angle(s14,a,50,&pulse));
        CHECK(fabs(pulse-base-20)<1e-9);
    }
    double home_a,q;
    CHECK(servo_configuration_angle_from_feedback(s14,ROBOT_INSTALLED_ENDPOINTS[0][1].home.voltage_V,&home_a));
    CHECK(joint_angle_from_servo(&s14->mapping,home_a,&q)==JOINT_MAPPING_OK);
    CHECK(fabs(q-ROBOT_GEOMETRY.joint[0][1].model_home_rad)<1e-12);
    CHECK(fabs(s14->limits.servo_max_deg-(home_a-5))<1e-10);
    CHECK(s14->mapping.servo_home_deg!=original.joint[0][1].mapping.servo_home_deg);

    //Cached feedback changes immediately, without inventing a new ADC timestamp.
    CHECK(!servo_configuration_set_s14_offsets(&installed,0,0));
    const ServoConfiguration zero_offsets=installed;
    voltage[1]=1.715;
    servo_feedback_initialize(&ROBOT_FEEDBACK_SETTINGS,&installed);
    for(int n=0;n<150;n++) {advance(1000);servo_feedback_update(ai_now_us);}
    FeedbackDiagnosticSnapshot before,after;
    JointFeedbackSnapshot qb,qa;
    servo_feedback_get_diagnostics(&before);servo_feedback_get_snapshot(&qb);
    CHECK(qb.joint[0][1].quality==MEASUREMENT_VALID);
    CHECK(!servo_configuration_set_s14_offsets(&installed,0.05,20));
    servo_feedback_refresh_joint(LEG_FL,JOINT_HIP_PITCH);
    servo_feedback_get_diagnostics(&after);servo_feedback_get_snapshot(&qa);
    CHECK(after.joint[0][1].mean_voltage_V==before.joint[0][1].mean_voltage_V);
    CHECK(qa.joint[0][1].sampled_at_us==qb.joint[0][1].sampled_at_us);
    CHECK(qa.joint[0][1].value_rad!=qb.joint[0][1].value_rad);
    CHECK(!servo_configuration_set_s14_offsets(&installed,0,0));
    servo_feedback_refresh_joint(LEG_FL,JOINT_HIP_PITCH);
    servo_feedback_get_snapshot(&qa);
    CHECK(fabs(qa.joint[0][1].value_rad-qb.joint[0][1].value_rad)<1e-12);
    //Restoring zero must match zero, even when the configured default is nonzero.
    CHECK(memcmp(&installed,&zero_offsets,sizeof(installed))==0);

    //A table offset cancels in HOME-relative angles when the voltage curve is linear.
    ServoCalibrationPoint linear[]={{0,0.3,2},{180,3.3,12}};
    ServoCalibration line={linear,2};
    double a,h,shift_a,shift_h;
    CHECK(servo_angle_from_feedback(&line,1.3,&a));
    CHECK(servo_angle_from_feedback(&line,2.3,&h));
    CHECK(servo_angle_from_feedback(&line,1.4,&shift_a));
    CHECK(servo_angle_from_feedback(&line,2.4,&shift_h));
    CHECK(fabs((a-h)-(shift_a-shift_h))<1e-10);

    //Exercise the real JSON handler and PWM service, with fake hardware only.
    configure();voltage[1]=1.715;Serial.capacity=16000;
    servo_test_app_initialize();run_bench(150000);
    int old_writes=writes;
    cJSON *r=request("set_s14_offsets",params(0,1,",\"feedback_V\":0.05,\"pwm_us\":20"));
    CHECK(accepted(r) && writes==old_writes);
    CHECK(cJSON_GetObjectItem(status(r),"control_epoch")->valueint==1);
    cJSON_Delete(r);
    //A stale enable request cannot use a pre-adjustment reference.
    r=request("enable_hold",params(0,1,",\"mode\":\"single_joint\""));
    CHECK(!accepted(r) && writes==old_writes);cJSON_Delete(r);
    std::string enable_params=params(0,1,",\"mode\":\"single_joint\"",1);
    Serial.input="{\"version\":1,\"type\":\"request\",\"module\":\"servo_test\",\"id\":9999,\"command\":\"enable_hold\",\"params\":"+enable_params+"}\n";
    run_bench(4000);CHECK(output().progress==OUTPUT_IN_PROGRESS);
    old_writes=writes;
    r=request("set_s14_offsets",params(0,1,",\"feedback_V\":0,\"pwm_us\":0",1));
    CHECK(!accepted(r) && writes==old_writes);cJSON_Delete(r);
    CHECK(attached[1] && output().commanded[0][1].pulse_us==1390);
    int old_low=low_calls;
    r=request("set_s14_offsets",params(0,1,",\"feedback_V\":0,\"pwm_us\":0",1));
    CHECK(!accepted(r) && attached[1] && low_calls==old_low && writes==old_writes);cJSON_Delete(r);
    r=request("disable_pwm");CHECK(accepted(r));cJSON_Delete(r);
    //Repeating Enable with unchanged voltage must not accumulate the PWM correction.
    for(int n=0;n<3;n++) {
        r=request("enable_hold",params(0,1,",\"mode\":\"single_joint\"",1));CHECK(accepted(r));cJSON_Delete(r);
        CHECK(output().commanded[0][1].pulse_us==1390);
        r=request("disable_pwm");CHECK(accepted(r));cJSON_Delete(r);
    }
    r=request("set_s14_offsets",params(0,1,",\"feedback_V\":0,\"pwm_us\":-20",1));
    CHECK(accepted(r));cJSON_Delete(r);
    r=request("enable_hold",params(0,1,",\"mode\":\"single_joint\"",2));CHECK(accepted(r));cJSON_Delete(r);
    CHECK(output().commanded[0][1].pulse_us==1320);
    r=request("disable_pwm");CHECK(accepted(r));cJSON_Delete(r);
    r=request("enable_hold",params(1,1,",\"mode\":\"single_joint\"",2));CHECK(accepted(r));cJSON_Delete(r);
    //S14 can change while an unrelated joint holds; that joint's pulse is untouched.
    old_writes=writes;unsigned int other_pulse=output().commanded[1][1].pulse_us;
    r=request("set_s14_offsets",params(0,1,",\"feedback_V\":0,\"pwm_us\":0",2));
    CHECK(accepted(r) && writes==old_writes && attached[4]);cJSON_Delete(r);
    CHECK(output().commanded[1][1].pulse_us==other_pulse);
    r=request("disable_pwm");CHECK(accepted(r));cJSON_Delete(r);
    ServoConfiguration restarted;servo_configuration_prepare(&restarted);
    CHECK(restarted.joint[0][1].temporary_offsets.feedback_V==TEMP_OFFSET_FEEDBACK_V);
    CHECK(restarted.joint[0][1].temporary_offsets.pwm_us==TEMP_OFFSET_PWM_US);
}
int main(int argc,char **argv)
{
    if(argc>1 && strcmp(argv[1],"bench")==0) bench_tests(argc>2 ? argv[2] : "");
    else if(argc>1 && strcmp(argv[1],"offsets")==0) offset_tests();
    else service_tests();
    printf("AI-only %s: %d checks passed. No robot connected.\n",argc>1 ? argv[1] : "output",checks);
    return 0;
}
