// These UART modules are linked separately in the firmware and their own tests.
#include "internal/luna_protocol.h"
#include "internal/odometry_protocol.h"
const char *luna_protocol_handle(const char *,const cJSON *,uint64_t,cJSON **out)
{ *out=nullptr;return "COMM_UNKNOWN_COMMAND"; }
const char *odometry_protocol_handle(const char *,const cJSON *,uint64_t,cJSON **out)
{ *out=nullptr;return "COMM_UNKNOWN_COMMAND"; }
