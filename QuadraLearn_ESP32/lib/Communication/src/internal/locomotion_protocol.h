/** Private production adapter: JSON <-> public Locomotion records. No movement loop. */
#ifndef QUADRALEARN_LOCOMOTION_PROTOCOL_H
#define QUADRALEARN_LOCOMOTION_PROTOCOL_H
#include "locomotion.h"
#include "cJSON.h"

const char *locomotion_protocol_handle(const char *command, const cJSON *params,
                                      const RequestContext *request, RequestResult *out,
                                      int *include_status);
const char *locomotion_protocol_code_name(LocoCode code);
cJSON *locomotion_protocol_write_reply(const RequestResult *result, int include_status);
cJSON *locomotion_protocol_write_status(void);
#endif
