/*
 * Shared IMU service: turn complete sensor reports into cached measurements.
 * The private UART driver owns acquisition; this file owns frame conversion.
 * Bad data retain their last values/times with invalid quality, never motor actions.
 * Unknown mounting still permits the bench to inspect sensor-frame measurements.
 */
#include "imu.h"
#include "internal/bno08x_uart.h"
#include "internal/imu_port.h"
#include <math.h>
#include <string.h>

static ImuSettings settings;
static ImuMountGeometry mounting;
static ImuSnapshot snapshot;
static ImuDiagnosticSnapshot diagnostic;
static uint64_t previous_update_us;
static int initialized;

//Validate software capacities and protocol timing, not robot movement limits.
static int settings_valid(const ImuSettings *s)
{
    return s && s->uart_port>=1 && s->uart_port<=2 && s->reset_gpio==-1 &&
        s->rx_gpio>=0 && s->rx_gpio<=48 && s->tx_gpio>=0 && s->tx_gpio<=48 &&
        s->rx_gpio!=s->tx_gpio && s->baud_rate==3000000 &&
        s->rx_buffer_bytes>=256 && s->rx_buffer_bytes<=16384 &&
        s->orientation_period_us>0 && s->gyro_period_us>0 &&
        s->boot_wait_us>0 && s->response_timeout_us>0 && s->retry_period_us>0 &&
        s->missing_report_us>s->orientation_period_us && s->missing_report_us>s->gyro_period_us &&
        s->partial_packet_timeout_us>0 && s->tx_byte_spacing_us>=100 &&
        s->rx_bytes_per_update>0 && s->rx_bytes_per_update<=1024 &&
        s->packets_per_update>0 && s->packets_per_update<=8 &&
        s->calibration_timeout_us>0 && s->save_timeout_us>0 &&
        bno08x_calibration_config_valid(&s->calibration);
}

//R_BI must be a confirmed proper rotation, not an arbitrary scale or reflection.
static int mounting_valid(const ImuMountGeometry *m)
{
    if (!m || !m->axes_verified) return 0;
    const double (*R)[3]=m->R_BI;
    for (int i=0;i<3;i++) for (int j=0;j<3;j++) {
        double product=0;
        for (int k=0;k<3;k++) product+=R[i][k]*R[j][k];
        if (!isfinite(product) || fabs(product-(i==j ? 1.0:0.0))>1e-4) return 0;
    }
    double det=R[0][0]*(R[1][1]*R[2][2]-R[1][2]*R[2][1])
        -R[0][1]*(R[1][0]*R[2][2]-R[1][2]*R[2][0])
        +R[0][2]*(R[1][0]*R[2][1]-R[1][1]*R[2][0]);
    return fabs(det-1.0)<1e-4;
}

//Extract Z-Y-X angles: R_WB = Rz(yaw) Ry(pitch) Rx(roll).
static void matrix_to_angles(const double R[3][3], double rpy[3])
{
    double sp=-R[2][0];
    if (sp>1) sp=1;
    if (sp<-1) sp=-1;
    rpy[0]=atan2(R[2][1],R[2][2]);
    rpy[1]=asin(sp);
    rpy[2]=atan2(R[1][0],R[0][0]);
}

//Record the time belonging to this new report, not the time of a later getter.
static void record_stream(ImuStreamDiagnostic *stream, const BnoReport *r)
{
    if (stream->count && r->received_at_us>=stream->received_at_us) {
        stream->last_gap_us=r->received_at_us-stream->received_at_us;
        if (stream->last_gap_us>stream->max_gap_us) stream->max_gap_us=stream->last_gap_us;
    }
    stream->count++; stream->quality=MEASUREMENT_VALID; stream->accuracy=r->accuracy;
    stream->sampled_at_us=r->sampled_at_us; stream->received_at_us=r->received_at_us;
    stream->report_offset_us=r->report_offset_us;
}

//Publish one checked report; returns usability in sensor axes even if mounting is unknown.
static int receive_report(const BnoReport *r)
{
    if (r->sensor_id==0x08) {
        double norm2=0;
        for (int i=0;i<4;i++) norm2+=r->values[i]*r->values[i];
        //A unit quaternion permits tiny quantization error, not zero or corrupted scale.
        if (!isfinite(norm2) || fabs(norm2-1.0)>0.1) {
            diagnostic.orientation.quality=MEASUREMENT_INVALID_VALUE;
            diagnostic.last_problem=IMU_PROBLEM_QUATERNION; diagnostic.problem_count++;
            return 0;
        }
        double norm=sqrt(norm2), q[4];
        for (int i=0;i<4;i++) diagnostic.quaternion_WI[i]=q[i]=r->values[i]/norm;
        double w=q[0], x=q[1], y=q[2], z=q[3];
        double R_WI[3][3]={
            {1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)},
            {2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)},
            {2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)}
        };
        matrix_to_angles(R_WI,diagnostic.sensor_rpy_rad);
        record_stream(&diagnostic.orientation,r);
        snapshot.orientation_accuracy=r->accuracy;
        if (diagnostic.mounting_verified) {
            double R_WB[3][3]={}, rpy[3];
            //R_WB = R_WI * transpose(R_BI); mounting is applied before Euler extraction.
            for (int i=0;i<3;i++) for (int j=0;j<3;j++)
                for (int k=0;k<3;k++) R_WB[i][j]+=R_WI[i][k]*mounting.R_BI[j][k];
            matrix_to_angles(R_WB,rpy);
            snapshot.roll={rpy[0],MEASUREMENT_VALID,r->sampled_at_us};
            snapshot.pitch={rpy[1],MEASUREMENT_VALID,r->sampled_at_us};
            snapshot.yaw={rpy[2],MEASUREMENT_VALID,r->sampled_at_us};
        }
    } else {
        for (int i=0;i<3;i++) diagnostic.sensor_gyro_rad_s[i]=r->values[i];
        record_stream(&diagnostic.gyro,r);
        snapshot.gyro_accuracy=r->accuracy;
        if (diagnostic.mounting_verified) {
            //omega_B = R_BI * omega_I.
            for (int i=0;i<3;i++) {
                snapshot.gyro.xyz_rad_s[i]=0;
                for (int j=0;j<3;j++) snapshot.gyro.xyz_rad_s[i]+=mounting.R_BI[i][j]*r->values[j];
            }
            snapshot.gyro.quality=MEASUREMENT_VALID;
            snapshot.gyro.sampled_at_us=r->sampled_at_us;
        }
    }
    return 1;
}

//Prepare cached records and UART; sensor startup is advanced by update(), not waited for here.
int imu_initialize(const ImuSettings *s, const ImuMountGeometry *m)
{
    initialized=0; previous_update_us=0;
    memset(&snapshot,0,sizeof(snapshot)); memset(&diagnostic,0,sizeof(diagnostic));
    snapshot.roll.value_rad=snapshot.pitch.value_rad=snapshot.yaw.value_rad=NAN;
    for (int i=0;i<3;i++) {
        snapshot.gyro.xyz_rad_s[i]=NAN;
        diagnostic.sensor_rpy_rad[i]=diagnostic.sensor_gyro_rad_s[i]=NAN;
    }
    for (int i=0;i<4;i++) diagnostic.quaternion_WI[i]=NAN;
    if (!settings_valid(s)) {
        diagnostic.state=IMU_SETUP_ERROR;
        diagnostic.problem=diagnostic.last_problem=IMU_PROBLEM_SETTINGS;
        return 0;
    }
    settings=*s;
    memset(&mounting,0,sizeof(mounting)); if (m) mounting=*m;
    diagnostic.mounting_verified=mounting_valid(m);
    if (!imu_port_initialize(&settings)) {
        diagnostic.state=IMU_SETUP_ERROR;
        diagnostic.problem=diagnostic.last_problem=IMU_PROBLEM_UART_SETUP;
        return 0;
    }
    bno08x_initialize(&settings,&diagnostic,receive_report,imu_port_clock_us());
    snapshot.reference_epoch=diagnostic.reference_epoch;
    initialized=1; return 1;
}

//Do a bounded slice of acquisition, keep quality/time honest, then return to the application.
void imu_update(uint64_t now_us)
{
    if (!initialized) return;
    uint64_t begin_us=imu_port_clock_us();
    if (previous_update_us && now_us>=previous_update_us && now_us-previous_update_us>diagnostic.max_service_gap_us)
        diagnostic.max_service_gap_us=now_us-previous_update_us;
    previous_update_us=now_us;
    uint32_t previous_epoch=diagnostic.reference_epoch;
    bno08x_update(now_us);
    if (previous_epoch!=diagnostic.reference_epoch) {
        diagnostic.orientation.quality=diagnostic.gyro.quality=MEASUREMENT_UNAVAILABLE;
        snapshot.reference_epoch=diagnostic.reference_epoch;
    }
    if (!diagnostic.mounting_verified) {
        snapshot.roll.quality=snapshot.pitch.quality=snapshot.yaw.quality=MEASUREMENT_UNAVAILABLE;
        snapshot.gyro.quality=MEASUREMENT_UNAVAILABLE;
    } else {
        snapshot.roll.quality=snapshot.pitch.quality=snapshot.yaw.quality=diagnostic.orientation.quality;
        snapshot.gyro.quality=diagnostic.gyro.quality;
    }
    diagnostic.last_update_us=imu_port_clock_us()-begin_us;
    if (diagnostic.last_update_us>diagnostic.max_update_us) diagnostic.max_update_us=diagnostic.last_update_us;
}

//Copy the latest body measurements without acquiring data or clearing flags.
void imu_get_snapshot(ImuSnapshot *out) { if (out) *out=snapshot; }

//Copy acquisition diagnostics, including sensor-frame readings for mounting checks.
void imu_get_diagnostics(ImuDiagnosticSnapshot *out) { if (out) *out=diagnostic; }

//Queue calibration flags; update() sends the command and collects its acknowledgement.
ImuCalibrationRequestResult imu_configure_calibration(const ImuCalibrationConfig *config, uint32_t *id)
{
    if (!initialized) return IMU_REQUEST_NOT_READY;
    return bno08x_calibration_request(IMU_CAL_CONFIGURE,config,id,imu_port_clock_us());
}

//Ask which calibration processes the sensor currently enables.
ImuCalibrationRequestResult imu_read_calibration(uint32_t *id)
{
    if (!initialized) return IMU_REQUEST_NOT_READY;
    return bno08x_calibration_request(IMU_CAL_READ,NULL,id,imu_port_clock_us());
}

//Request one explicit flash save; completion must be read from its operation record.
ImuCalibrationRequestResult imu_save_calibration(uint32_t *id)
{
    if (!initialized) return IMU_REQUEST_NOT_READY;
    return bno08x_calibration_request(IMU_CAL_SAVE,NULL,id,imu_port_clock_us());
}

//Copy the latest control result without sending another sensor request.
void imu_get_calibration_snapshot(ImuCalibrationSnapshot *out)
{
    if (!out) return;
    if (initialized) bno08x_get_calibration(out);
    else { memset(out,0,sizeof(*out)); out->sensor_status=-1; }
}
