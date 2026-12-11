/** Production PC/Pi JSON router; not a bench controller. Diagram: 17C-17E.
 * One application owns UART consumption and calls update repeatedly.
 */
#ifndef QUADRALEARN_REQUEST_ROUTER_H
#define QUADRALEARN_REQUEST_ROUTER_H
#include <stdbool.h>
#include <stdint.h>
#include "communication_settings.h"
struct LocomotionConfig;
struct cJSON;

/** Optional app-owned routes. Only the trial app registers its extra commands. */
typedef struct {
    const char *application;
    struct cJSON *(*handle)(const char *module, const char *command, const struct cJSON *params,
        uint32_t request_id, uint64_t now_us, bool link_healthy);
    void (*add_status)(struct cJSON *status);
    void (*add_info)(struct cJSON *info);
} RequestRouterExtension;

typedef struct {
    bool heartbeat_seen;
    bool healthy;
    uint64_t last_heartbeat_at_us; /**< ESP32 receive time, not the peer's clock. */
    uint32_t loss_count; /**< Changes even if a late heartbeat arrives in the same update. */
} ControlLinkSnapshot;

#ifdef __cplusplus
extern "C" {
#endif
/** Initialize once after transport and Locomotion; retain settings for the runtime. */
void request_router_initialize(const CommunicationSettings *settings, const struct LocomotionConfig *locomotion_settings);
/** Parse at most one available request; retain replies and schedule cached status. */
void request_router_update(uint64_t now_us);
/** Copy cached health; no UART reading, timestamp refresh or flag clearing. */
void request_router_get_link_snapshot(ControlLinkSnapshot *out);
/** Register after initialize; lifetime must cover the application. No second UART reader. */
void request_router_set_extension(const RequestRouterExtension *extension);
#ifdef __cplusplus
}
#endif

/* Normal wire routes:
 * system/get_info: settings and capabilities. system/heartbeat: refresh link health.
 * locomotion/<public command>: one C API call.
 * feedback/get_snapshot, imu/get_snapshot: shared measured records in reply.data.
 * kinematics/get_foot_positions: measured FK; required max_age_us, optional leg.
 * Trial-only routes stay in the application extension, not these production handlers.
 * Each request has version=1,type="request",id,module,command,params.
 * Unknown/malformed requests get accepted=false and COMM_*; unrecoverable id is null.
 * One immediate reply per request. Automatic status has no request id.
 * The peer waits for the immediate reply, not the operation's completion.
 */
#endif
