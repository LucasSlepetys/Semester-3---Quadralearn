/*
 * AI VALIDATION ONLY: fake UART/clock/ADC, never connects to or commands a robot.
 * Exercises the real protocol, shared transforms and bench JSON coordinator.
 * A passing test establishes software behaviour, not physical accuracy or timing.
 */
#include "imu.h"
#include "hardware_settings.h"
#include "robot_geometry.h"
#include "internal/imu_port.h"
#include "internal/feedback_adc.h"
#include "imu_test/imu_test_app.h"
#include "Arduino.h"
#include "cJSON.h"
#include <deque>
#include <vector>
#include <string>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>

uint64_t ai_now_us=1000000;
AiSerial Serial;
static int checks;
#define CHECK(x) do { checks++; if(!(x)) { std::fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); std::exit(1); } } while(0)
static std::deque<uint8_t> incoming;
static std::vector<uint8_t> outgoing;
static bool out_started, out_escape, online=true, tx_available=true, auto_reports=true;
static bool game_enabled, gyro_enabled;
static uint8_t sensor_sequence[6];
static uint64_t next_game, next_gyro, last_tx;
static unsigned int read_bytes, write_bytes, uart_errors, adc_reads, feature_count;
static unsigned int reset_requests, product_requests;
static double angle=0;
static ImuSettings active_settings;
static ImuCalibrationConfig device_calibration;
static unsigned int configure_requests, read_requests, save_requests;
static bool drop_control, wrong_config;
static bool configure_omits_on_table, read_omits_on_table;
static uint8_t control_status;
static std::vector<uint8_t> last_control_reply;

static void put16(std::vector<uint8_t>& v,size_t at,int x)
{ v[at]=(uint8_t)x; v[at+1]=(uint8_t)(x>>8); }
static void put32(std::vector<uint8_t>& v,size_t at,uint32_t x)
{ for(int i=0;i<4;i++) v[at+i]=(uint8_t)(x>>(8*i)); }
static std::vector<uint8_t> frame(uint8_t channel,const std::vector<uint8_t>& p,int sequence=-1)
{
    std::vector<uint8_t> raw(5), result={0x7e};
    raw[0]=1; put16(raw,1,(int)p.size()+4); raw[3]=channel;
    raw[4]=sequence<0?sensor_sequence[channel]++:(uint8_t)sequence;
    raw.insert(raw.end(),p.begin(),p.end());
    for(uint8_t b:raw) { if(b==0x7e || b==0x7d) { result.push_back(0x7d); b^=0x20; } result.push_back(b); }
    result.push_back(0x7e); return result;
}
static void inject(const std::vector<uint8_t>& bytes)
{ incoming.insert(incoming.end(),bytes.begin(),bytes.end()); }
static std::vector<uint8_t> game_report(double roll,int accuracy=3,int base_ticks=10,bool zero=false)
{
    std::vector<uint8_t> p(17,0); p[0]=0xfb; put32(p,1,base_ticks);
    p[5]=8; p[7]=(uint8_t)accuracy;
    if(!zero) { put16(p,9,(int)std::lround(std::sin(roll/2)*16384)); put16(p,15,(int)std::lround(std::cos(roll/2)*16384)); }
    return p;
}
static std::vector<uint8_t> gyro_report(int x=512,int y=-256,int z=126)
{
    std::vector<uint8_t> p(15,0); p[0]=0xfb; p[1]=10; p[5]=2; p[7]=3;
    put16(p,9,x); put16(p,11,y); put16(p,13,z); return p;
}

//Build independent quaternion fixtures: q_WI = q_WB * q_BI.
static void quaternion_product(const double a[4],const double b[4],double out[4])
{
    out[0]=a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3];
    out[1]=a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2];
    out[2]=a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1];
    out[3]=a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0];
}
static std::vector<uint8_t> body_report(double roll,double pitch,double yaw)
{
    const double x[4]={std::cos(roll/2),std::sin(roll/2),0,0};
    const double y[4]={std::cos(pitch/2),0,std::sin(pitch/2),0};
    const double z[4]={std::cos(yaw/2),0,0,std::sin(yaw/2)};
    const double mount[4]={std::sqrt(0.5),0,0,std::sqrt(0.5)};
    double yx[4], body[4], sensor[4];
    quaternion_product(y,x,yx); quaternion_product(z,yx,body); quaternion_product(body,mount,sensor);
    std::vector<uint8_t> p=game_report(0);
    for(int i=0;i<3;i++) put16(p,9+2*i,(int)std::lround(sensor[i+1]*16384));
    put16(p,15,(int)std::lround(sensor[0]*16384)); return p;
}

//This emulates the documented command bytes, including report configuration contents.
static void host_packet(const std::vector<uint8_t>& p)
{
    if(!online) return;
    CHECK(p.size()>=6 && p[0]==1);
    if(p[3]==1 && p[5]==1) {
        reset_requests++; game_enabled=gyro_enabled=false;
        device_calibration={0,0,1,0,0}; //Runtime flags must be reapplied after reset.
        memset(sensor_sequence,0,sizeof(sensor_sequence));
        inject(frame(1,{1}));
    } else if(p[3]==2 && p[5]==0xf9) {
        product_requests++;
        std::vector<uint8_t> id(16,0); id[0]=0xf8; put32(id,4,10004095);
        inject(frame(2,id));
    } else if(p[3]==2 && p[5]==0xfd) {
        CHECK(p.size()==22);
        unsigned int period=(unsigned)p[10]|((unsigned)p[11]<<8)|((unsigned)p[12]<<16)|((unsigned)p[13]<<24);
        CHECK(period==20000); CHECK(p[6]==8 || p[6]==2); feature_count++;
        if(p[6]==8) { game_enabled=true; next_game=ai_now_us; }
        else { gyro_enabled=true; next_gyro=ai_now_us; }
        std::vector<uint8_t> response(p.begin()+5,p.end()); response[0]=0xfc;
        inject(frame(2,response));
    } else if(p[3]==2 && p[5]==0xf2) {
        CHECK(p.size()==17 && (p[7]==0x07 || p[7]==0x06));
        std::vector<uint8_t> response(16,0);
        response[0]=0xf1; response[2]=p[7]; response[3]=p[6]; response[5]=control_status;
        if(p[7]==0x06) {
            save_requests++;
            for(size_t i=8;i<p.size();i++) CHECK(p[i]==0);
        } else {
            if(p[11]==0) {
                configure_requests++;
                device_calibration={p[8],p[9],p[10],p[12],p[13]};
            } else { CHECK(p[11]==1); read_requests++; }
            response[6]=(uint8_t)device_calibration.accelerometer;
            response[7]=(uint8_t)device_calibration.gyroscope;
            response[8]=(uint8_t)device_calibration.magnetometer;
            response[9]=(uint8_t)device_calibration.planar_accelerometer;
            response[10]=(uint8_t)device_calibration.on_table_gyroscope;
            if((p[11]==0 && configure_omits_on_table) || (p[11]==1 && read_omits_on_table)) response[10]=0;
            if(wrong_config) response[8]^=1;
        }
        last_control_reply=response;
        if(!drop_control) inject(frame(2,response));
    } else CHECK(false);
}

int imu_port_initialize(const ImuSettings *s)
{ active_settings=*s; return 1; }
int imu_port_read_byte(void)
{ if(incoming.empty()) return -1; int b=incoming.front(); incoming.pop_front(); read_bytes++; return b; }
int imu_port_write_byte(uint8_t b)
{
    if(!tx_available) return 0;
    CHECK(!last_tx || ai_now_us-last_tx>=active_settings.tx_byte_spacing_us);
    last_tx=ai_now_us; write_bytes++;
    if(b==0x7e) {
        if(out_started && !outgoing.empty()) host_packet(outgoing);
        outgoing.clear(); out_started=true; out_escape=false;
    } else if(out_started) {
        if(out_escape) { b^=0x20; out_escape=false; }
        else if(b==0x7d) { out_escape=true; return 1; }
        outgoing.push_back(b);
    }
    return 1;
}
unsigned int imu_port_rx_pending(void) { return (unsigned int)incoming.size(); }
unsigned int imu_port_take_errors(void) { unsigned int n=uart_errors; uart_errors=0; return n; }
uint64_t imu_port_clock_us(void) { return ai_now_us; }
void feedback_adc_reset(void) {}
FeedbackProblem feedback_adc_configure(int,const FeedbackSettings*) { return FEEDBACK_PROBLEM_NONE; }
int feedback_adc_read(int,double *v,uint64_t *t) { *v=1.5; *t=ai_now_us; adc_reads++; return 1; }

static void device_step(void)
{
    if(!online || !auto_reports) return;
    if(game_enabled && ai_now_us>=next_game) { inject(frame(3,game_report(angle))); next_game=ai_now_us+20000; }
    if(gyro_enabled && ai_now_us>=next_gyro) { inject(frame(3,gyro_report())); next_gyro=ai_now_us+20000; }
}
static void tick(bool bench=false,uint64_t step=1000)
{
    ai_now_us+=step; device_step(); read_bytes=write_bytes=0;
    if(bench) imu_test_app_update(); else imu_update(ai_now_us);
    CHECK(read_bytes<=active_settings.rx_bytes_per_update);
    CHECK(write_bytes<=1);
}
static void ticks(int n,bool bench=false) { for(int i=0;i<n;i++) tick(bench); }
static ImuDiagnosticSnapshot diag(void) { ImuDiagnosticSnapshot d; imu_get_diagnostics(&d); return d; }
static ImuSnapshot snapshot(void) { ImuSnapshot s; imu_get_snapshot(&s); return s; }
static ImuCalibrationSnapshot cal(void) { ImuCalibrationSnapshot s; imu_get_calibration_snapshot(&s); return s; }
static ImuMountGeometry identity(void)
{ ImuMountGeometry m={}; m.axes_verified=1; for(int i=0;i<3;i++) m.R_BI[i][i]=1; return m; }
static void reset_device(void)
{
    incoming.clear(); outgoing.clear(); out_started=out_escape=false;
    online=tx_available=auto_reports=true; game_enabled=gyro_enabled=false;
    last_tx=0; uart_errors=feature_count=reset_requests=product_requests=0;
    memset(sensor_sequence,0,sizeof(sensor_sequence)); angle=0.25;
    configure_requests=read_requests=save_requests=0;
    drop_control=wrong_config=false; control_status=0; last_control_reply.clear();
    configure_omits_on_table=read_omits_on_table=false;
}
static void start(const ImuMountGeometry *mount)
{
    reset_device(); CHECK(imu_initialize(&ROBOT_IMU_SETTINGS,mount));
    CHECK(snapshot().roll.quality==MEASUREMENT_UNAVAILABLE);
    ticks(900); CHECK(diag().state==IMU_STREAMING);
    CHECK(reset_requests==1 && product_requests==1 && feature_count==2);
    CHECK(configure_requests==1 && save_requests==0);
    CHECK(read_requests==1); //Configure acknowledgement is followed by explicit read-back.
    CHECK(cal().settings_known && cal().settings.accelerometer==1 && cal().settings.gyroscope==0 &&
          cal().settings.magnetometer==0 && cal().settings.planar_accelerometer==0 && cal().settings.on_table_gyroscope==0);
}

static void test_core(void)
{
    ImuMountGeometry m=identity();
    start(&m);
    CHECK(diag().device_part_number==10004095);
    CHECK(diag().orientation_interval_us==20000 && diag().gyro_interval_us==20000);
    CHECK(std::fabs(snapshot().roll.value_rad-angle)<0.0002);
    CHECK(std::fabs(snapshot().gyro.xyz_rad_s[0]-1.0)<1e-12);
    CHECK(std::fabs(snapshot().gyro.xyz_rad_s[1]+0.5)<1e-12);
    CHECK(snapshot().roll.sampled_at_us<=ai_now_us);
    ImuSnapshot a=snapshot(), b=snapshot(); CHECK(std::memcmp(&a,&b,sizeof(a))==0);
    CHECK(diag().orientation.sampled_at_us==diag().orientation.received_at_us-1000);
    std::puts("PASS: asynchronous startup, report configuration, quaternion/gyro units and cached getters.");

    auto_reports=false; incoming.clear();
    auto bytes=frame(3,game_report(0.5));
    uint32_t count=diag().orientation.count;
    inject(std::vector<uint8_t>(bytes.begin(),bytes.begin()+7)); tick();
    CHECK(diag().orientation.count==count);
    ticks(20); CHECK(diag().orientation.count==count);
    inject(std::vector<uint8_t>(bytes.begin()+7,bytes.end())); tick();
    CHECK(diag().orientation.count==count+1);
    CHECK(std::fabs(snapshot().roll.value_rad-0.5)<0.0002);
    a=snapshot(); inject(bytes); tick();
    CHECK(diag().duplicate_packets>0); CHECK(snapshot().roll.sampled_at_us==a.roll.sampled_at_us);
    inject(frame(3,game_report(0.4,0))); tick();
    CHECK(snapshot().roll.quality==MEASUREMENT_VALID && snapshot().orientation_accuracy==0);
    a=snapshot(); inject(frame(3,game_report(0,3,10,true))); tick();
    CHECK(snapshot().roll.quality==MEASUREMENT_INVALID_VALUE);
    CHECK(snapshot().roll.value_rad==a.roll.value_rad && snapshot().roll.sampled_at_us==a.roll.sampled_at_us);
    CHECK(diag().last_problem==IMU_PROBLEM_QUATERNION);
    inject(frame(3,game_report(0.6,3,-100000))); tick();
    CHECK(diag().last_problem==IMU_PROBLEM_TIMESTAMP);
    CHECK(snapshot().roll.sampled_at_us==a.roll.sampled_at_us);
    inject(frame(3,gyro_report(125,126,-126))); tick(); //Both escaped bytes 0x7d / 0x7e.
    CHECK(std::fabs(snapshot().gyro.xyz_rad_s[1]-126.0/512)<1e-12);
    std::puts("PASS: fragmented/escaped packets, duplicate rejection, quality and invalid-value retention.");

    inject({0x7e,1,20,0,3}); tick(); ticks(101);
    CHECK(diag().packet_timeouts>0);
    inject(frame(3,game_report(0.2))); tick(); CHECK(snapshot().roll.quality==MEASUREMENT_VALID);
    auto oversized=std::vector<uint8_t>(1300,0x55); oversized[0]=0x7e; oversized[1]=1; oversized.back()=0x7e;
    inject(oversized); ticks(12); CHECK(diag().malformed_packets>0);
    uart_errors=1; tick(); CHECK(diag().uart_errors==1);
    auto_reports=true; ticks(30); a=snapshot(); uint32_t epoch=a.reference_epoch;
    online=false; incoming.clear(); ticks(501);
    CHECK(diag().state==IMU_RETRY_WAIT);
    CHECK(snapshot().roll.quality==MEASUREMENT_UNAVAILABLE && snapshot().reference_epoch>epoch);
    CHECK(snapshot().roll.value_rad==a.roll.value_rad && snapshot().roll.sampled_at_us==a.roll.sampled_at_us);
    online=true; ticks(2000); CHECK(diag().state==IMU_STREAMING);
    epoch=snapshot().reference_epoch; inject(frame(1,{1})); tick();
    CHECK(snapshot().reference_epoch>epoch && snapshot().roll.quality==MEASUREMENT_UNAVAILABLE);
    ticks(500); CHECK(diag().state==IMU_STREAMING);
    std::puts("PASS: packet timeout/overflow, report loss, retained values and automatic reset recovery.");

    start(NULL); CHECK(diag().orientation.quality==MEASUREMENT_VALID);
    CHECK(snapshot().roll.quality==MEASUREMENT_UNAVAILABLE && !diag().mounting_verified);
    m=identity(); m.R_BI[0][0]=0; m.R_BI[0][1]=-1; m.R_BI[1][0]=1; m.R_BI[1][1]=0;
    start(&m);
    CHECK(std::fabs(snapshot().gyro.xyz_rad_s[0]-0.5)<1e-12);
    CHECK(std::fabs(snapshot().gyro.xyz_rad_s[1]-1.0)<1e-12);
    //R_WI=Rx(angle), R_BI=Rz(90): body pitch=angle, yaw=-90, roll=0.
    CHECK(std::fabs(snapshot().pitch.value_rad-angle)<0.0002);
    CHECK(std::fabs(snapshot().yaw.value_rad+1.57079632679)<0.0002);
    m.R_BI[0][0]=2; start(&m); CHECK(!diag().mounting_verified);
    std::puts("PASS: unconfigured mounting, proper rotation validation and nontrivial body-frame transforms.");

    reset_device(); online=false; tx_available=false; m=identity();
    CHECK(imu_initialize(&ROBOT_IMU_SETTINGS,&m)); ticks(1500);
    CHECK(diag().state==IMU_RETRY_WAIT && diag().tx_bytes==0);
    tx_available=online=true; ticks(2200); CHECK(diag().state==IMU_STREAMING);
    ai_now_us=0xffffffffULL-100000; start(&m); CHECK(snapshot().roll.sampled_at_us>0xffffffffULL);
    ImuSettings invalid=ROBOT_IMU_SETTINGS; invalid.tx_byte_spacing_us=1;
    CHECK(!imu_initialize(&invalid,&m)); CHECK(diag().problem==IMU_PROBLEM_SETTINGS);
    std::puts("PASS: unavailable UART TX, missing sensor, 64-bit time and invalid acquisition settings.");
}

//Use the real configured mounting, through UART parsing and the public snapshot.
static void test_robot_frame(void)
{
    start(&ROBOT_GEOMETRY.imu_mount);
    CHECK(diag().mounting_verified);
    auto_reports=false; incoming.clear();
    const double poses[][3]={
        {0,0,0}, {0.2,0,0}, {-0.2,0,0}, {0,0.2,0}, {0,-0.2,0},
        {0,0,0.3}, {0,0,-0.3}, {0.35,-0.21,0.52}, {-0.3,0.24,-0.6},
        {0.2,-0.3,3.13}, {-0.2,0.3,-3.13}
    };
    for(const auto& pose:poses) {
        inject(frame(3,body_report(pose[0],pose[1],pose[2]))); tick();
        ImuSnapshot a=snapshot();
        CHECK(a.roll.quality==MEASUREMENT_VALID && a.pitch.quality==MEASUREMENT_VALID && a.yaw.quality==MEASUREMENT_VALID);
        CHECK(std::fabs(a.roll.value_rad-pose[0])<0.0003);
        CHECK(std::fabs(a.pitch.value_rad-pose[1])<0.0003);
        double dy=a.yaw.value_rad-pose[2];
        CHECK(std::fabs(std::atan2(std::sin(dy),std::cos(dy)))<0.0003);
        CHECK(a.roll.sampled_at_us==diag().orientation.sampled_at_us);
        a.roll.value_rad=99; CHECK(snapshot().roll.value_rad!=99); //Consumers receive a copy.
    }
    //Sensor x -> robot y; sensor y -> robot -x; z is unchanged, for both signs.
    for(int axis=0;axis<3;axis++) for(int sign=-1;sign<=1;sign+=2) {
        int v[3]={}; v[axis]=sign*512;
        inject(frame(3,gyro_report(v[0],v[1],v[2]))); tick();
        double expected[3]={-v[1]/512.0,v[0]/512.0,v[2]/512.0};
        CHECK(snapshot().gyro.quality==MEASUREMENT_VALID);
        for(int i=0;i<3;i++) CHECK(std::fabs(snapshot().gyro.xyz_rad_s[i]-expected[i])<1e-12);
    }
    CHECK(save_requests==0);
    std::puts("PASS: configured robot axes, both tilt directions, combined rotations, yaw wrapping and gyro axes.");
}

static void test_calibration(void)
{
    ImuMountGeometry m=identity(); start(&m);
    uint32_t id=0;
    CHECK(imu_read_calibration(&id)==IMU_REQUEST_QUEUED);
    CHECK(id==cal().operation_id && cal().result==IMU_CAL_PENDING);
    CHECK(imu_save_calibration(NULL)==IMU_REQUEST_BUSY);
    ticks(40); CHECK(cal().result==IMU_CAL_SUCCEEDED && read_requests==2);
    ImuCalibrationConfig invalid=ROBOT_IMU_SETTINGS.calibration; invalid.accelerometer=2;
    CHECK(imu_configure_calibration(&invalid,NULL)==IMU_REQUEST_INVALID_CONFIG);
    CHECK(imu_configure_calibration(&ROBOT_IMU_SETTINGS.calibration,&id)==IMU_REQUEST_QUEUED);
    ticks(80); CHECK(cal().result==IMU_CAL_SUCCEEDED && configure_requests==2);
    std::puts("PASS: startup reapplies exact calibration flags; read/configure are asynchronous and serialized.");

    drop_control=true;
    uint32_t reports=diag().orientation.count;
    CHECK(imu_save_calibration(&id)==IMU_REQUEST_QUEUED); ticks(50);
    CHECK(save_requests==1 && cal().result==IMU_CAL_PENDING && diag().orientation.count>reports);
    auto bad=last_control_reply; bad[3]++; inject(frame(2,bad)); tick();
    CHECK(cal().result==IMU_CAL_PENDING); //A different command sequence cannot confirm this save.
    inject(frame(2,last_control_reply)); tick();
    CHECK(cal().operation_id==id && cal().result==IMU_CAL_SUCCEEDED && cal().sensor_status==0);
    inject(frame(2,last_control_reply)); tick(); CHECK(save_requests==1);
    auto a=cal(), b=cal(); CHECK(std::memcmp(&a,&b,sizeof(a))==0);
    std::puts("PASS: queued save is not success; only its matching positive sensor reply confirms storage.");

    drop_control=false; control_status=7;
    CHECK(imu_save_calibration(NULL)==IMU_REQUEST_QUEUED); ticks(40);
    CHECK(cal().result==IMU_CAL_SENSOR_ERROR && cal().sensor_status==7);
    control_status=0; wrong_config=true;
    CHECK(imu_configure_calibration(&ROBOT_IMU_SETTINGS.calibration,NULL)==IMU_REQUEST_QUEUED); ticks(80);
    CHECK(cal().result==IMU_CAL_SETTINGS_MISMATCH);
    wrong_config=false; drop_control=true;
    CHECK(imu_read_calibration(NULL)==IMU_REQUEST_QUEUED); ticks(2001);
    CHECK(cal().result==IMU_CAL_TIMED_OUT && diag().state==IMU_STREAMING);
    inject(frame(2,last_control_reply)); tick(); CHECK(cal().result==IMU_CAL_TIMED_OUT);
    std::puts("PASS: sensor errors, unexpected flags and late/missing replies remain failures; never automatic success.");

    //A flash pause gets the save deadline, while report freshness remains inspectable.
    CHECK(imu_save_calibration(NULL)==IMU_REQUEST_QUEUED); ticks(40);
    auto_reports=false; incoming.clear(); uint32_t resets=diag().reset_count;
    ticks(1000); CHECK(diag().state==IMU_STREAMING && cal().result==IMU_CAL_PENDING);
    CHECK(diag().reset_count==resets && ai_now_us-diag().orientation.received_at_us>500000);
    auto_reports=true; inject(frame(2,last_control_reply)); tick();
    CHECK(cal().result==IMU_CAL_SUCCEEDED); CHECK(diag().state==IMU_STREAMING);
    unsigned int saves=save_requests;
    CHECK(imu_save_calibration(NULL)==IMU_REQUEST_QUEUED); ticks(5001);
    CHECK(cal().result==IMU_CAL_TIMED_OUT && save_requests==saves+1);
    ticks(2000); CHECK(save_requests==saves+1);
    std::puts("PASS: report processing continues; flash pause is bounded and an unconfirmed save is never retried.");

    CHECK(imu_save_calibration(NULL)==IMU_REQUEST_QUEUED); ticks(40);
    inject(frame(1,{1})); tick();
    CHECK(cal().result==IMU_CAL_INTERRUPTED && !cal().settings_known);
    CHECK(imu_save_calibration(NULL)==IMU_REQUEST_NOT_READY);
    saves=save_requests; drop_control=false; ticks(600);
    CHECK(diag().state==IMU_STREAMING && cal().settings_known && save_requests==saves);
    CHECK(cal().settings.magnetometer==0 && cal().settings.on_table_gyroscope==0);
    tx_available=false;
    CHECK(imu_save_calibration(NULL)==IMU_REQUEST_QUEUED); ticks(5001);
    CHECK(cal().result==IMU_CAL_TIMED_OUT && diag().state==IMU_RETRY_WAIT);
    CHECK(save_requests==saves);
    tx_available=true; ticks(2000); CHECK(diag().state==IMU_STREAMING && save_requests==saves);
    std::puts("PASS: reset interrupts pending controls, restores runtime flags and does not replay saves.");
}

//BNO085 3.2.13 returns R5=0 for either request; the normal profile must work with that reply.
static void test_calibration_startup_mismatch(void)
{
    ImuMountGeometry m=identity();
    reset_device(); configure_omits_on_table=read_omits_on_table=true;
    CHECK(imu_initialize(&ROBOT_IMU_SETTINGS,&m)); ticks(1000);
    CHECK(cal().result==IMU_CAL_SUCCEEDED && cal().sensor_status==0 && cal().settings_known);
    CHECK(cal().settings.on_table_gyroscope==0 && diag().state==IMU_STREAMING);
    CHECK(diag().problem_count==0 && reset_requests==1 && save_requests==0);
    CHECK(imu_read_calibration(NULL)==IMU_REQUEST_QUEUED); ticks(40);
    CHECK(cal().result==IMU_CAL_SUCCEEDED && cal().settings.on_table_gyroscope==0);
    inject(frame(1,{1})); tick(); ticks(600);
    CHECK(cal().result==IMU_CAL_SUCCEEDED && diag().state==IMU_STREAMING && save_requests==0);
    std::puts("PASS: BNO085 zero on-table readback matches the normal profile, including after reset; no save sent.");

    //An explicit request for the extra flag still needs confirmation; no comparison is bypassed.
    ImuSettings extended=ROBOT_IMU_SETTINGS; extended.calibration.on_table_gyroscope=1;
    reset_device(); configure_omits_on_table=true;
    CHECK(imu_initialize(&extended,&m)); ticks(1000);
    CHECK(diag().state==IMU_STREAMING && cal().result==IMU_CAL_SUCCEEDED);
    CHECK(read_requests==1 && cal().settings.on_table_gyroscope==1);
    std::puts("PASS: an incomplete configure echo is checked by explicit read-back, not rejected prematurely.");

    reset_device(); configure_omits_on_table=read_omits_on_table=true;
    CHECK(imu_initialize(&extended,&m)); ticks(1000);
    CHECK(diag().state==IMU_STREAMING && cal().result==IMU_CAL_SETTINGS_MISMATCH);
    CHECK(cal().sensor_status==0 && cal().settings_known && cal().settings.on_table_gyroscope==0);
    CHECK(diag().orientation.count>0 && diag().gyro.count>0 && diag().reset_count==1);
    uint32_t count=diag().orientation.count; ticks(5000);
    CHECK(diag().orientation.count>count && diag().reset_count==1 && diag().recovery_count==0);
    CHECK(configure_requests==1 && read_requests==1 && save_requests==0);
    CHECK(imu_read_calibration(NULL)==IMU_REQUEST_QUEUED); ticks(40);
    CHECK(cal().result==IMU_CAL_SUCCEEDED && cal().settings.on_table_gyroscope==0);
    std::puts("PASS: persistent real flag differences stay visible; readings continue without reset loops or saves.");

    reset_device(); control_status=7;
    CHECK(imu_initialize(&ROBOT_IMU_SETTINGS,&m)); ticks(1000);
    CHECK(diag().state==IMU_STREAMING && cal().result==IMU_CAL_SENSOR_ERROR && read_requests==0);
    CHECK(save_requests==0 && diag().reset_count==1);
    reset_device(); drop_control=true;
    CHECK(imu_initialize(&ROBOT_IMU_SETTINGS,&m)); ticks(3000);
    CHECK(diag().state==IMU_STREAMING && cal().result==IMU_CAL_TIMED_OUT);
    CHECK(save_requests==0 && diag().reset_count==1);
    std::puts("PASS: calibration rejection/timeout does not prevent diagnostic streaming; no success is invented.");
}

static void test_bench(const char *fixture)
{
    reset_device(); Serial.input.clear(); Serial.output.clear(); Serial.capacity=64;
    imu_test_app_initialize(); ticks(1100,true);
    CHECK(diag().state==IMU_STREAMING && diag().mounting_verified);
    CHECK(Serial.output.find("\"module\":\"imu_test\"")!=std::string::npos);
    Serial.input="{\"version\":1,\"type\":\"request\",\"id\":42,\"module\":\"imu_test\",\"command\":\"set_feedback_test\",\"params\":{\"enabled\":true}}\n";
    ticks(400,true); CHECK(adc_reads>0);
    CHECK(Serial.output.find("\"id\":42")!=std::string::npos);
    CHECK(Serial.output.find("\"feedback_enabled\":true")!=std::string::npos);
    uint32_t reports=diag().orientation.count; unsigned int old_adc=adc_reads;
    Serial.capacity=0; ticks(600,true);
    CHECK(diag().orientation.count>reports && adc_reads>old_adc); //PC backpressure must not stop either service.
    Serial.capacity=64;
    Serial.input="{\"version\":1,\"type\":\"request\",\"id\":43,\"module\":\"imu_test\",\"command\":\"enable_pwm\",\"params\":{}}\n";
    ticks(200,true);
    CHECK(Serial.output.find("UNKNOWN_COMMAND")!=std::string::npos);
    Serial.input="{\"version\":1,\"type\":\"request\",\"id\":44,\"module\":\"imu_test\",\"command\":\"save_calibration\",\"params\":{}}\n";
    ticks(200,true);
    CHECK(Serial.output.find("PHYSICAL_REVIEW_REQUIRED")!=std::string::npos && save_requests==0);
    Serial.input="{\"version\":1,\"type\":\"request\",\"id\":45,\"module\":\"imu_test\",\"command\":\"save_calibration\",\"params\":{\"reviewed\":true}}\n";
    ticks(400,true); CHECK(save_requests==1 && cal().result==IMU_CAL_SUCCEEDED);
    size_t pos=0, lines=0, valid_body_records=0;
    while(true) {
        size_t end=Serial.output.find('\n',pos); if(end==std::string::npos) break;
        std::string line=Serial.output.substr(pos,end-pos); pos=end+1;
        CHECK(line.size()<6144); //The existing PC transport still has sufficient capacity.
        cJSON *record=cJSON_Parse(line.c_str()); CHECK(record!=NULL);
        cJSON *status=cJSON_GetObjectItemCaseSensitive(record,"status"); CHECK(cJSON_IsObject(status));
        CHECK(cJSON_IsFalse(cJSON_GetObjectItemCaseSensitive(status,"pwm_available")));
        CHECK(cJSON_IsObject(cJSON_GetObjectItemCaseSensitive(status,"calibration")));
        //The PC receives shared converted angles and shared drawing bounds, not a second mapping.
        cJSON *rpy=cJSON_GetObjectItemCaseSensitive(status,"body_rpy_rad");
        cJSON *quality=cJSON_GetObjectItemCaseSensitive(status,"body_orientation_quality");
        if(cJSON_IsString(quality) && std::strcmp(quality->valuestring,"VALID")==0) {
            CHECK(cJSON_IsNumber(cJSON_GetArrayItem(rpy,0)));
            CHECK(std::fabs(cJSON_GetArrayItem(rpy,0)->valuedouble)<0.0002);
            CHECK(std::fabs(cJSON_GetArrayItem(rpy,1)->valuedouble-angle)<0.0002);
            valid_body_records++;
        } //Startup messages correctly have no angles yet.
        cJSON *chassis=cJSON_GetObjectItemCaseSensitive(status,"chassis");
        CHECK(cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(chassis,"verified")));
        for(int i=0;i<3;i++) {
            CHECK(std::fabs(cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(chassis,"min_B_m"),i)->valuedouble-ROBOT_GEOMETRY.chassis.min_B_m[i])<1e-9);
            CHECK(std::fabs(cJSON_GetArrayItem(cJSON_GetObjectItemCaseSensitive(chassis,"max_B_m"),i)->valuedouble-ROBOT_GEOMETRY.chassis.max_B_m[i])<1e-9);
        }
        CHECK((line.size()+1)*4*10<115200); //Four updates/s still fit the existing UART baud rate.
        if(fixture) { std::ofstream out(fixture); out<<line; }
        cJSON_Delete(record); lines++;
    }
    CHECK(lines>=3 && valid_body_records>=3);
    std::puts("PASS: real bench JSON, combined Feedback sampling, PC backpressure and no PWM command path.");
}

int main(int argc,char **argv)
{
    test_core(); test_robot_frame(); test_calibration(); test_calibration_startup_mismatch(); test_bench(argc>1?argv[1]:NULL);
    std::printf("AI HOST-ONLY PASS: %d checks. Physical IMU timing/mounting still require the robot.\n",checks);
    return 0;
}
