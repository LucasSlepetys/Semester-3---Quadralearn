/*
 * BNO085 full UART: escaped SHTP frames, two SH-2 reports and cooperative setup.
 * This narrow driver avoids the waiting startup/read calls in Adafruit_BNO08x.
 * Protocol: CEVA BNO08X datasheet 1.17; SH-2 reference implementation (sh2.c,
 * sh2_SensorValue.c). Game quaternion is Q14; calibrated gyro is Q9 [rad/s].
 * https://github.com/ceva-dsp/sh2  https://www.ceva-ip.com/wp-content/uploads/BNO080_085-Datasheet.pdf
 */
#include "bno08x_uart.h"
#include "imu_port.h"
#include <string.h>

enum { GAME=0x08, GYRO=0x02, FRAME_CAPACITY=1024, TX_CAPACITY=64 };
static const ImuSettings *settings;
static ImuDiagnosticSnapshot *diag;
static BnoReportHandler publish;
static uint8_t frame[FRAME_CAPACITY], tx[TX_CAPACITY], out_sequence[6];
static uint8_t last_sequence[6], sequence_known[6];
static unsigned int frame_size, tx_size, tx_index;
static int in_frame, escaped, discard_frame, game_seen, gyro_seen;
static uint64_t frame_start_us, last_rx_us, deadline_us, next_tx_us;
static uint64_t game_received_us, gyro_received_us;
static ImuCalibrationSnapshot calibration;
static ImuCalibrationConfig requested_calibration;
static uint8_t command_sequence, pending_sequence, pending_command;
static uint64_t calibration_deadline_us;
static uint64_t report_grace_until_us;
static int startup_calibration_sent;
static int verifying_calibration;

static uint16_t u16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1]<<8); }
static uint32_t u32(const uint8_t *p)
{ return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }
static int64_t s32(const uint8_t *p)
{ uint32_t v=u32(p); return v & 0x80000000u ? (int64_t)v-0x100000000LL : v; }
static double signed_q(const uint8_t *p, double scale)
{ unsigned int v=u16(p); return (v>=32768 ? (int)v-65536 : (int)v)/scale; }
static void put32(uint8_t *p, uint32_t v)
{ for (int i=0;i<4;i++) p[i]=(uint8_t)(v>>(8*i)); }

//Retain the latest problem for inspection, even after streaming recovers.
static void problem(ImuProblem code)
{ diag->last_problem=code; diag->problem_count++; }

//A reset cannot confirm an unfinished save; keep that operation explicitly interrupted.
static void interrupt_calibration(uint64_t now_us)
{
    calibration.settings_known=0;
    if (calibration.result==IMU_CAL_PENDING) {
        calibration.result=IMU_CAL_INTERRUPTED; calibration.completed_at_us=now_us;
    }
    startup_calibration_sent=0;
}

//A recovery attempt has a deadline; it never spins or changes any motor output.
static void retry(ImuProblem code, uint64_t now_us)
{
    problem(code); diag->problem=code; diag->state=IMU_RETRY_WAIT;
    diag->recovery_count++; diag->reference_epoch++;
    deadline_us=now_us+settings->retry_period_us;
    tx_size=tx_index=0; game_seen=gyro_seen=0;
    interrupt_calibration(now_us);
}

//Keep previous readings, but start a new sensor reference/configuration epoch.
static void sensor_reset(uint64_t now_us)
{
    int expected=diag->state==IMU_BOOT_WAIT || diag->state==IMU_RESET_SENDING || diag->state==IMU_RESET_WAIT;
    diag->reset_count++; diag->reference_epoch++;
    if (!expected) { problem(IMU_PROBLEM_SENSOR_RESET); diag->problem=IMU_PROBLEM_SENSOR_RESET; }
    diag->state=IMU_RESET_WAIT; deadline_us=now_us+settings->boot_wait_us;
    game_seen=gyro_seen=0; tx_size=tx_index=0;
    memset(sequence_known,0,sizeof(sequence_known));
    memset(out_sequence,0,sizeof(out_sequence));
    interrupt_calibration(now_us);
}

//Small control packets fit this fixed queue; transmit bytes on later update calls.
static void queue_packet(uint8_t channel, const uint8_t *payload, unsigned int length)
{
    uint8_t packet[24];
    unsigned int n=length+4;
    packet[0]=(uint8_t)n; packet[1]=0; packet[2]=channel;
    packet[3]=out_sequence[channel]++;
    memcpy(packet+4,payload,length);
    tx_size=tx_index=0;
    tx[tx_size++]=0x7e; tx[tx_size++]=1;
    for (unsigned int i=0;i<n;i++) {
        uint8_t byte=packet[i];
        if (byte==0x7e || byte==0x7d) { tx[tx_size++]=0x7d; byte^=0x20; }
        tx[tx_size++]=byte;
    }
    tx[tx_size++]=0x7e;
}

//Set Feature: periodic reports, no batching, no magnetic orientation request.
static void queue_feature(uint8_t sensor, uint32_t period_us)
{
    uint8_t payload[17]={0xfd,sensor,0};
    put32(payload+5,period_us);
    queue_packet(2,payload,sizeof(payload));
}

//Only the five documented enable bits are accepted.
int bno08x_calibration_config_valid(const ImuCalibrationConfig *c)
{
    if (!c) return 0;
    const int flags[]={c->accelerometer,c->gyroscope,c->magnetometer,c->planar_accelerometer,c->on_table_gyroscope};
    for (unsigned int i=0;i<sizeof(flags)/sizeof(flags[0]);i++)
        if (flags[i]!=0 && flags[i]!=1) return 0;
    return 1;
}

static int same_calibration(const ImuCalibrationConfig *a,const ImuCalibrationConfig *b)
{
    return a->accelerometer==b->accelerometer && a->gyroscope==b->gyroscope &&
        a->magnetometer==b->magnetometer && a->planar_accelerometer==b->planar_accelerometer &&
        a->on_table_gyroscope==b->on_table_gyroscope;
}

//Command Request 0xF2: own sequence number, command, then nine parameters.
static void queue_calibration(ImuCalibrationAction action,const ImuCalibrationConfig *c,uint64_t now_us)
{
    uint8_t p[12]={0xf2,command_sequence++,0};
    p[2]=action==IMU_CAL_SAVE ? 0x06 : 0x07;
    if (action==IMU_CAL_READ) p[6]=1; //Get ME Calibration subcommand.
    if (action==IMU_CAL_CONFIGURE) {
        requested_calibration=*c;
        p[3]=(uint8_t)c->accelerometer; p[4]=(uint8_t)c->gyroscope; p[5]=(uint8_t)c->magnetometer;
        p[7]=(uint8_t)c->planar_accelerometer; p[8]=(uint8_t)c->on_table_gyroscope;
        calibration.settings_known=0;
    }
    pending_sequence=p[1]; pending_command=p[2];
    verifying_calibration=0;
    calibration.action=action; calibration.result=IMU_CAL_PENDING; calibration.operation_id++;
    calibration.reference_epoch=diag->reference_epoch; calibration.sensor_status=-1;
    calibration.started_at_us=now_us; calibration.completed_at_us=0;
    calibration_deadline_us=now_us+(action==IMU_CAL_SAVE ? settings->save_timeout_us : settings->calibration_timeout_us);
    queue_packet(2,p,sizeof(p));
}

//Accept only the reply to this operation, never an old or unrelated acknowledgement.
static void calibration_response(const uint8_t *r,uint64_t now_us)
{
    if (calibration.result!=IMU_CAL_PENDING || r[2]!=pending_command || r[3]!=pending_sequence) return;
    if (!r[5] && calibration.action==IMU_CAL_CONFIGURE && !verifying_calibration) {
        //Configuration success is R0=0. Read the enabled flags explicitly before comparing.
        uint8_t read[12]={0xf2,command_sequence++,0x07,0,0,0,1};
        pending_sequence=read[1]; verifying_calibration=1;
        queue_packet(2,read,sizeof(read));
        return;
    }
    calibration.sensor_status=r[5]; calibration.completed_at_us=now_us;
    calibration.result=r[5] ? IMU_CAL_SENSOR_ERROR : IMU_CAL_SUCCEEDED;
    if (calibration.action==IMU_CAL_SAVE) report_grace_until_us=now_us+settings->missing_report_us;
    if (!r[5] && pending_command==0x07) {
        ImuCalibrationConfig c={r[6],r[7],r[8],r[9],r[10]};
        calibration.settings_known=bno08x_calibration_config_valid(&c);
        calibration.settings=c;
        if (!calibration.settings_known || (calibration.action==IMU_CAL_CONFIGURE && !same_calibration(&c,&requested_calibration)))
            calibration.result=IMU_CAL_SETTINGS_MISMATCH;
    }
    if (calibration.result!=IMU_CAL_SUCCEEDED) problem(IMU_PROBLEM_CALIBRATION);
}

//One live request at a time; a queue acceptance does not mean that it succeeded.
ImuCalibrationRequestResult bno08x_calibration_request(ImuCalibrationAction action,
    const ImuCalibrationConfig *c,uint32_t *id,uint64_t now_us)
{
    if (diag->state!=IMU_STREAMING) return IMU_REQUEST_NOT_READY;
    if (calibration.result==IMU_CAL_PENDING || tx_index<tx_size) return IMU_REQUEST_BUSY;
    if ((action!=IMU_CAL_CONFIGURE && action!=IMU_CAL_READ && action!=IMU_CAL_SAVE) ||
        (action==IMU_CAL_CONFIGURE && !bno08x_calibration_config_valid(c))) return IMU_REQUEST_INVALID_CONFIG;
    queue_calibration(action,c,now_us);
    if (id) *id=calibration.operation_id;
    return IMU_REQUEST_QUEUED;
}

//No communication happens in this getter.
void bno08x_get_calibration(ImuCalibrationSnapshot *out) { if (out) *out=calibration; }

//Decode concatenated selected reports; never guess an unknown report's length.
static void sensor_reports(const uint8_t *p, unsigned int n, uint64_t start_us, uint64_t now_us)
{
    int64_t reference=0;
    unsigned int at=0;
    while (at<n) { //Bounded by the fixed frame capacity, not waiting for UART.
        unsigned int id=p[at], length=0;
        if (id==0xfb || id==0xfa) length=5;
        else if (id==GAME) length=12;
        else if (id==GYRO) length=10;
        else if (id==0xef) length=2;
        else { diag->unsupported_reports++; problem(IMU_PROBLEM_UNSUPPORTED_REPORT); return; }
        if (at+length>n) { diag->malformed_packets++; problem(IMU_PROBLEM_PACKET); return; }
        const uint8_t *r=p+at;
        if (id==0xfb) reference=-s32(r+1);
        else if (id==0xfa) reference+=s32(r+1);
        else if ((id==GAME || id==GYRO) &&
                 (diag->state==IMU_WAITING_REPORTS || diag->state==IMU_STREAMING)) {
            BnoReport report={};
            report.sensor_id=id; report.accuracy=r[2]&3;
            report.report_offset_us=(reference+((r[2]&0xfc)<<6)+r[3])*100;
            int64_t stamp=(int64_t)start_us+report.report_offset_us;
            if (stamp<0 || (uint64_t)stamp>now_us) {
                problem(IMU_PROBLEM_TIMESTAMP);
                if (id==GAME) diag->orientation.quality=MEASUREMENT_INVALID_VALUE;
                else diag->gyro.quality=MEASUREMENT_INVALID_VALUE;
                at+=length; continue;
            }
            report.sampled_at_us=(uint64_t)stamp; report.received_at_us=now_us;
            if (id==GAME) {
                report.values[0]=signed_q(r+10,16384.0);
                for (int i=0;i<3;i++) report.values[i+1]=signed_q(r+4+2*i,16384.0);
            } else {
                for (int i=0;i<3;i++) report.values[i]=signed_q(r+4+2*i,512.0);
            }
            if (publish(&report)) {
                if (id==GAME) { game_seen=1; game_received_us=now_us; }
                else { gyro_seen=1; gyro_received_us=now_us; }
            }
        }
        at+=length;
    }
}

//A UART frame holds a protocol byte followed by one SHTP transfer.
static void decode_frame(uint64_t now_us)
{
    if (frame_size<1 || frame[0]!=1) return;
    if (frame_size<5) { diag->malformed_packets++; problem(IMU_PROBLEM_PACKET); return; }
    const uint8_t *p=frame+1;
    unsigned int length=u16(p)&0x7fff, channel=p[2];
    if (length!=frame_size-1 || length<4 || channel>=6 || (p[1]&0x80)) {
        //Continuation transfers are outside this two-report, no-batching driver.
        diag->malformed_packets++; problem(IMU_PROBLEM_PACKET); return;
    }
    unsigned int n=length-4; const uint8_t *payload=p+4;
    if (channel==1 && n==1 && payload[0]==1) {
        diag->packets++; sensor_reset(now_us); return;
    }
    if (sequence_known[channel]) {
        if (p[3]==last_sequence[channel]) { diag->duplicate_packets++; return; }
        if (p[3]!=(uint8_t)(last_sequence[channel]+1)) {
            diag->sequence_gaps++; problem(IMU_PROBLEM_SEQUENCE);
        }
    }
    last_sequence[channel]=p[3]; sequence_known[channel]=1; diag->packets++;
    if (channel==2) {
        for (unsigned int at=0;at<n;) {
            unsigned int id=payload[at], size;
            if (id==0xf8 || id==0xf1 || id==0xf3) size=16;
            else if (id==0xfc) size=17;
            else return;
            if (at+size>n) { diag->malformed_packets++; problem(IMU_PROBLEM_PACKET); return; }
            const uint8_t *r=payload+at;
            if (id==0xf8 && diag->state==IMU_IDENTIFYING) {
                diag->device_part_number=u32(r+4);
                diag->state=IMU_CONFIGURING_CALIBRATION;
                startup_calibration_sent=0;
                deadline_us=now_us+settings->response_timeout_us;
            }
            if (id==0xf1) calibration_response(r,now_us);
            if (id==0xfc) {
                if (r[1]==GAME) diag->orientation_interval_us=u32(r+5);
                if (r[1]==GYRO) diag->gyro_interval_us=u32(r+5);
            }
            at+=size;
        }
    } else if (channel==3 || channel==4) sensor_reports(payload,n,frame_start_us,now_us);
    //Channel 0 advertisements are informational; fixed BNO085 channels are used above.
}

//Escaping and partial-frame state survive between calls; a delimiter permits resync.
static int receive_byte(uint8_t byte, uint64_t now_us)
{
    if (byte==0x7e) {
        int completed=in_frame && frame_size>0;
        if (completed && !discard_frame && !escaped) decode_frame(now_us);
        else if (completed && escaped) { diag->malformed_packets++; problem(IMU_PROBLEM_PACKET); }
        in_frame=1; escaped=discard_frame=0; frame_size=0;
        frame_start_us=last_rx_us=now_us;
        return completed;
    }
    if (!in_frame || discard_frame) return 0;
    if (!frame_size && !escaped) frame_start_us=now_us;
    last_rx_us=now_us;
    if (escaped) { byte^=0x20; escaped=0; }
    else if (byte==0x7d) { escaped=1; return 0; }
    if (frame_size==sizeof(frame)) {
        discard_frame=1; diag->malformed_packets++; problem(IMU_PROBLEM_PACKET); return 0;
    }
    frame[frame_size++]=byte;
    return 0;
}

//Advance at most one setup stage; a deadline never becomes an in-function wait.
static void advance_state(uint64_t now_us)
{
    if (diag->state==IMU_RETRY_WAIT && now_us>=deadline_us) {
        diag->state=IMU_BOOT_WAIT; deadline_us=now_us+settings->boot_wait_us;
        memset(sequence_known,0,sizeof(sequence_known));
    } else if (diag->state==IMU_BOOT_WAIT && now_us>=deadline_us) {
        const uint8_t reset[]={1}; queue_packet(1,reset,1);
        diag->state=IMU_RESET_SENDING; deadline_us=now_us+settings->response_timeout_us;
    } else if (diag->state==IMU_RESET_SENDING && tx_index==tx_size) {
        diag->state=IMU_RESET_WAIT; deadline_us=now_us+settings->boot_wait_us;
    } else if (diag->state==IMU_RESET_WAIT && now_us>=deadline_us) {
        const uint8_t identify[]={0xf9,0}; queue_packet(2,identify,2);
        diag->state=IMU_IDENTIFYING; deadline_us=now_us+settings->response_timeout_us;
    } else if (diag->state==IMU_CONFIGURING_CALIBRATION) {
        if (!startup_calibration_sent && tx_index==tx_size) {
            queue_calibration(IMU_CAL_CONFIGURE,&settings->calibration,now_us);
            startup_calibration_sent=1;
        } else if (startup_calibration_sent && calibration.result!=IMU_CAL_PENDING) {
            //Calibration failure stays in its record. Resetting cannot fix a persistent flag difference.
            //Start measurements so the bench can inspect the sensor and retry explicitly.
            diag->state=IMU_CONFIGURING_GAME; deadline_us=now_us+settings->response_timeout_us;
        }
    } else if (diag->state==IMU_CONFIGURING_GAME && tx_index==tx_size) {
        queue_feature(GAME,settings->orientation_period_us); diag->state=IMU_CONFIGURING_GYRO;
        deadline_us=now_us+settings->response_timeout_us;
    } else if (diag->state==IMU_CONFIGURING_GYRO && tx_index==tx_size) {
        queue_feature(GYRO,settings->gyro_period_us); diag->state=IMU_WAITING_REPORTS;
        deadline_us=now_us+settings->response_timeout_us;
    } else if (diag->state==IMU_WAITING_REPORTS && game_seen && gyro_seen && tx_index==tx_size) {
        diag->state=IMU_STREAMING; diag->problem=IMU_PROBLEM_NONE;
    } else if (diag->state==IMU_STREAMING) {
        //Flash can briefly pause reports; its own deadline bounds this exception.
        int saving=calibration.action==IMU_CAL_SAVE && calibration.result==IMU_CAL_PENDING;
        if (!saving && now_us>=report_grace_until_us &&
            (now_us-game_received_us>settings->missing_report_us || now_us-gyro_received_us>settings->missing_report_us))
            retry(IMU_PROBLEM_MISSING_REPORT,now_us);
    } else if (diag->state!=IMU_RETRY_WAIT && diag->state!=IMU_BOOT_WAIT &&
               diag->state!=IMU_RESET_WAIT && now_us>=deadline_us) {
        retry(IMU_PROBLEM_RESPONSE_TIMEOUT,now_us);
    }
}

//Reset protocol progress; later updates perform the actual setup.
void bno08x_initialize(const ImuSettings *s, ImuDiagnosticSnapshot *d,
                      BnoReportHandler handler, uint64_t now_us)
{
    settings=s; diag=d; publish=handler;
    frame_size=tx_size=tx_index=0; in_frame=escaped=discard_frame=0;
    game_seen=gyro_seen=0; next_tx_us=0;
    memset(&calibration,0,sizeof(calibration)); calibration.sensor_status=-1;
    command_sequence=0; startup_calibration_sent=0;
    report_grace_until_us=0;
    memset(out_sequence,0,sizeof(out_sequence)); memset(sequence_known,0,sizeof(sequence_known));
    diag->state=IMU_BOOT_WAIT; diag->reference_epoch=1;
    deadline_us=now_us+settings->boot_wait_us;
}

//Service available bytes, a setup step and at most one due transmit byte.
void bno08x_update(uint64_t now_us)
{
    if (calibration.result==IMU_CAL_PENDING && now_us>=calibration_deadline_us) {
        calibration.result=IMU_CAL_TIMED_OUT; calibration.completed_at_us=now_us;
        problem(IMU_PROBLEM_CALIBRATION);
        //A partially transmitted command needs resynchronization, not a second save attempt.
        if (tx_index<tx_size) retry(IMU_PROBLEM_CALIBRATION,now_us);
    }
    unsigned int errors=imu_port_take_errors();
    if (errors) {
        diag->uart_errors+=errors; problem(IMU_PROBLEM_RX_OVERFLOW);
        in_frame=escaped=discard_frame=0; frame_size=0;
    }
    if (in_frame && (frame_size || escaped) && now_us-last_rx_us>settings->partial_packet_timeout_us) {
        in_frame=escaped=discard_frame=0; frame_size=0;
        diag->packet_timeouts++; problem(IMU_PROBLEM_PACKET_TIMEOUT);
    }
    diag->rx_pending_bytes=imu_port_rx_pending();
    if (diag->rx_pending_bytes>diag->max_rx_pending_bytes) diag->max_rx_pending_bytes=diag->rx_pending_bytes;
    unsigned int packets=0;
    for (unsigned int i=0;i<settings->rx_bytes_per_update && packets<settings->packets_per_update;i++) {
        int value=imu_port_read_byte(); if (value<0) break;
        diag->rx_bytes++; packets+=receive_byte((uint8_t)value,now_us);
    }
    advance_state(now_us);
    if (tx_index<tx_size && now_us>=next_tx_us && imu_port_write_byte(tx[tx_index])) {
        tx_index++; diag->tx_bytes++;
        next_tx_us=imu_port_clock_us()+settings->tx_byte_spacing_us;
    }
}
