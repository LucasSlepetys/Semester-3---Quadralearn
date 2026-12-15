/**
 * @file luna_protocol.h
 * @brief Production UART JSON adapter for module "luna".
 *
 * Mirrors lib/Communication/src/internal/odometry_protocol.h so request_router.cpp
 * can dispatch "luna" requests directly.
 */
#ifndef QUADRALEARN_LUNA_PROTOCOL_H
#define QUADRALEARN_LUNA_PROTOCOL_H

#include <stdint.h>
#include "cJSON.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Handle a JSON request for module "luna".
 *
 * Supported commands:
 *  - "get_snapshot" (params: {})               -> snapshot + drained obstacle points (when VALID)
 *  - "start_sweep"  (params: {})               -> starts sweep; returns snapshot metadata (points_xy_m: [])
 *  - "stop_sweep"   (params: {})               -> stops sweep & homes servo; returns metadata (points_xy_m: [])
 *  - "set_angle"    (params: {"angle_rad": x}) -> stops sweep & commands finite in-bounds angle; returns metadata
 *
 * Follows odometry_protocol_handle() / sensor_protocol_handle() contract:
 *  - Success: returns NULL and sets *data to a newly allocated cJSON object owned by caller.
 *  - Error:   returns a COMM_* or LUNA_* error code string and leaves *data == NULL.
 */
const char *luna_protocol_handle(const char *command,
                                 const cJSON *params,
                                 uint64_t now_us,
                                 cJSON **data);

#ifdef __cplusplus
}
#endif

#endif /* QUADRALEARN_LUNA_PROTOCOL_H */
