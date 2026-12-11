/* Private, bounded BNO085 UART: two selected reports and calibration control replies. */
#ifndef QUADRALEARN_BNO08X_UART_H
#define QUADRALEARN_BNO08X_UART_H
#include "imu.h"
typedef struct {
    unsigned int sensor_id, accuracy;
    double values[4];               //Game: w,x,y,z; calibrated gyro: x,y,z.
    uint64_t sampled_at_us, received_at_us;
    int64_t report_offset_us;
} BnoReport;
typedef int (*BnoReportHandler)(const BnoReport *report); //1 if the sensor values are usable.
void bno08x_initialize(const ImuSettings *settings, ImuDiagnosticSnapshot *diagnostics,
                      BnoReportHandler handler, uint64_t now_us);
void bno08x_update(uint64_t now_us);
int bno08x_calibration_config_valid(const ImuCalibrationConfig *config);
ImuCalibrationRequestResult bno08x_calibration_request(ImuCalibrationAction action,
    const ImuCalibrationConfig *config, uint32_t *operation_id, uint64_t now_us);
void bno08x_get_calibration(ImuCalibrationSnapshot *out);
#endif
