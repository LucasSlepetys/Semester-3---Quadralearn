/** Shared JSON reply envelope for production handlers. No UART or robot actions. */
#ifndef QUADRALEARN_PROTOCOL_REPLY_H
#define QUADRALEARN_PROTOCOL_REPLY_H
#include <stdint.h>
#include "cJSON.h"

/** Create version/type/id/module/accepted/code. Caller owns the returned object.
 * Handlers add their payload as "data"; existing locomotion uses "status".
 * Return the object to the router, which sends and deletes it. NULL means allocation failure.
 * has_id is false only when a malformed request has no recoverable ID.
 */
cJSON *protocol_reply_create(int has_id, uint32_t id, const char *module,
                             int accepted, const char *code);
#endif
