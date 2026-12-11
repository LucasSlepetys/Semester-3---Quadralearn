/*
 * Common reply fields for the production PC/Pi protocol.
 * Module adapters add data without duplicating request IDs or wire metadata.
 * The router owns transmission and deletes the completed JSON object.
 */
#include "protocol_reply.h"

cJSON *protocol_reply_create(int has_id, uint32_t id, const char *module,
                             int accepted, const char *code)
{
    cJSON *o = cJSON_CreateObject();
    if (!o) return NULL;
    cJSON *request_id = has_id ? cJSON_CreateNumber(id) : cJSON_CreateNull();
    if (!request_id || !cJSON_AddItemToObject(o,"id",request_id)) {
        cJSON_Delete(request_id); cJSON_Delete(o); return NULL;
    }
    if (!cJSON_AddNumberToObject(o,"version",1) || !cJSON_AddStringToObject(o,"type","reply")
        || !cJSON_AddStringToObject(o,"module",module) || !cJSON_AddBoolToObject(o,"accepted",accepted)
        || !cJSON_AddStringToObject(o,"code",code)) {
        cJSON_Delete(o); return NULL;
    }
    return o;
}
