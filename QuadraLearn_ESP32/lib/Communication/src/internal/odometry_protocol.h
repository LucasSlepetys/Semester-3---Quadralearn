/** Production UART adapter for odometry/get_snapshot and odometry/reset. */
#ifndef QUADRALEARN_ODOMETRY_PROTOCOL_H
#define QUADRALEARN_ODOMETRY_PROTOCOL_H

#include <stdint.h>
#include "cJSON.h"

/** Follows sensor_protocol_handle():
 * Success: returns NULL and sets *data to a newly allocated cJSON object owned by caller.
 * Error: returns a COMM_* or ODOM_* string and leaves *data == NULL.
 */
const char *odometry_protocol_handle(const char *command,
                                     const cJSON *params,
                                     uint64_t now_us,
                                     cJSON **data);

#endif /* QUADRALEARN_ODOMETRY_PROTOCOL_H */