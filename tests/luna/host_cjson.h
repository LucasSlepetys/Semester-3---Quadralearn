#ifndef LUNA_HOST_CJSON_H
#define LUNA_HOST_CJSON_H

#include "cJSON.h"
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Reset allocation tracking and disable OOM failure injection. */
void host_cjson_reset_stats(void);

/**
 * Inject an allocation failure after `count` successful allocations (-1 disables).
 * Applies to node allocations and string duplications to exercise every OOM path.
 */
void host_cjson_set_fail_after(int count);

/** Number of currently live (unfreed) allocations (nodes + strings). Must return 0 after cJSON_Delete. */
int host_cjson_live_allocs(void);

/** Serialize a cJSON tree to unformatted RFC 8259 JSON in buf. Returns 1 on success, 0 on truncation/error. */
int host_cjson_serialize(const cJSON *item, char *buf, size_t cap);

#ifdef __cplusplus
}
#endif

#endif /* LUNA_HOST_CJSON_H */
