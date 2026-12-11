/** Production read requests; independent of calibration and bench applications. */
#ifndef QUADRALEARN_SENSOR_PROTOCOL_H
#define QUADRALEARN_SENSOR_PROTOCOL_H
#include <stdint.h>
#include "cJSON.h"

/** Router passes a recognized module, parsed command/params and ESP32 time.
 * Success: return NULL and transfer *data to the caller. Error: return COMM_*.
 * feedback/get_snapshot and imu/get_snapshot require {}.
 * kinematics/get_foot_positions requires max_age_us (positive integer), optional leg="FL/FR/RL/RR".
 * Data includes validity and ESP32 age; acceptance alone does not validate measurements.
 * To add a service, follow this adapter and add its module dispatch in request_router.cpp.
 */
const char *sensor_protocol_handle(const char *module, const char *command,
    const cJSON *params, uint64_t now_us, cJSON **data);
#endif
