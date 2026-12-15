/*
 * Minimal host-test implementation of the cJSON subset used by
 * lib/Communication/src/internal/luna_protocol.cpp and tests/luna/test_luna_protocol.cpp.
 *
 * Matches ESP-IDF cJSON 1.7.17 ownership semantics (including failed AddItem*
 * leaving child ownership with the caller) and adds allocation-leak tracking,
 * deterministic OOM fault injection, and unformatted JSON serialization.
 */
#include "host_cjson.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_live_allocs = 0;
static int g_fail_after = -1;

void host_cjson_reset_stats(void)
{
    g_live_allocs = 0;
    g_fail_after = -1;
}

void host_cjson_set_fail_after(int count)
{
    g_fail_after = count;
}

int host_cjson_live_allocs(void)
{
    return g_live_allocs;
}

static void *tracked_alloc(size_t sz)
{
    if (g_fail_after == 0) {
        return NULL;
    }
    if (g_fail_after > 0) {
        g_fail_after--;
    }
    void *p = calloc(1U, sz);
    if (p != NULL) {
        g_live_allocs++;
    }
    return p;
}

static void tracked_free(void *p)
{
    if (p != NULL) {
        g_live_allocs--;
        free(p);
    }
}

static char *tracked_strdup(const char *s)
{
    if (s == NULL) {
        return NULL;
    }
    size_t len = strlen(s) + 1U;
    char *copy = (char *)tracked_alloc(len);
    if (copy == NULL) {
        return NULL;
    }
    memcpy(copy, s, len);
    return copy;
}

static cJSON *new_item(int type)
{
    cJSON *item = (cJSON *)tracked_alloc(sizeof(cJSON));
    if (item == NULL) {
        return NULL;
    }
    item->type = type;
    return item;
}

CJSON_PUBLIC(void) cJSON_Delete(cJSON *item)
{
    while (item != NULL) {
        cJSON *next = item->next;
        if (item->child != NULL) {
            cJSON_Delete(item->child);
        }
        if (item->valuestring != NULL) {
            tracked_free(item->valuestring);
        }
        if (item->string != NULL) {
            tracked_free(item->string);
        }
        tracked_free(item);
        item = next;
    }
}

CJSON_PUBLIC(cJSON *) cJSON_CreateNull(void)
{
    return new_item(cJSON_NULL);
}

CJSON_PUBLIC(cJSON *) cJSON_CreateBool(cJSON_bool boolean)
{
    return new_item(boolean ? cJSON_True : cJSON_False);
}

CJSON_PUBLIC(cJSON *) cJSON_CreateNumber(double num)
{
    cJSON *item = new_item(cJSON_Number);
    if (item != NULL) {
        item->valuedouble = num;
        if (num >= 2147483647.0) {
            item->valueint = 2147483647;
        } else if (num <= -2147483648.0) {
            item->valueint = (-2147483647 - 1);
        } else if (isfinite(num)) {
            item->valueint = (int)num;
        }
    }
    return item;
}

CJSON_PUBLIC(cJSON *) cJSON_CreateString(const char *string)
{
    if (string == NULL) {
        return NULL;
    }
    cJSON *item = new_item(cJSON_String);
    if (item == NULL) {
        return NULL;
    }
    item->valuestring = tracked_strdup(string);
    if (item->valuestring == NULL) {
        cJSON_Delete(item);
        return NULL;
    }
    return item;
}

CJSON_PUBLIC(cJSON *) cJSON_CreateArray(void)
{
    return new_item(cJSON_Array);
}

CJSON_PUBLIC(cJSON *) cJSON_CreateObject(void)
{
    return new_item(cJSON_Object);
}

CJSON_PUBLIC(cJSON_bool) cJSON_AddItemToArray(cJSON *array, cJSON *item)
{
    if (array == NULL || item == NULL || array == item) {
        return 0;
    }
    if (array->child == NULL) {
        array->child = item;
        item->prev = item;
        item->next = NULL;
    } else {
        cJSON *tail = array->child->prev;
        tail->next = item;
        item->prev = tail;
        item->next = NULL;
        array->child->prev = item;
    }
    return 1;
}

CJSON_PUBLIC(cJSON_bool) cJSON_AddItemToObject(cJSON *object, const char *string, cJSON *item)
{
    if (object == NULL || string == NULL || item == NULL || object == item) {
        return 0;
    }
    char *key = tracked_strdup(string);
    if (key == NULL) {
        return 0;
    }
    if (item->string != NULL) {
        tracked_free(item->string);
    }
    item->string = key;
    return cJSON_AddItemToArray(object, item);
}

CJSON_PUBLIC(cJSON *) cJSON_AddNullToObject(cJSON * const object, const char * const name)
{
    cJSON *n = cJSON_CreateNull();
    if (n != NULL && cJSON_AddItemToObject(object, name, n)) {
        return n;
    }
    cJSON_Delete(n);
    return NULL;
}

CJSON_PUBLIC(cJSON *) cJSON_AddBoolToObject(cJSON * const object, const char * const name, const cJSON_bool boolean)
{
    cJSON *b = cJSON_CreateBool(boolean);
    if (b != NULL && cJSON_AddItemToObject(object, name, b)) {
        return b;
    }
    cJSON_Delete(b);
    return NULL;
}

CJSON_PUBLIC(cJSON *) cJSON_AddNumberToObject(cJSON * const object, const char * const name, const double number)
{
    cJSON *n = cJSON_CreateNumber(number);
    if (n != NULL && cJSON_AddItemToObject(object, name, n)) {
        return n;
    }
    cJSON_Delete(n);
    return NULL;
}

CJSON_PUBLIC(cJSON *) cJSON_AddStringToObject(cJSON * const object, const char * const name, const char * const string)
{
    cJSON *s = cJSON_CreateString(string);
    if (s != NULL && cJSON_AddItemToObject(object, name, s)) {
        return s;
    }
    cJSON_Delete(s);
    return NULL;
}

CJSON_PUBLIC(cJSON *) cJSON_AddArrayToObject(cJSON * const object, const char * const name)
{
    cJSON *a = cJSON_CreateArray();
    if (a != NULL && cJSON_AddItemToObject(object, name, a)) {
        return a;
    }
    cJSON_Delete(a);
    return NULL;
}

CJSON_PUBLIC(int) cJSON_GetArraySize(const cJSON *array)
{
    if (array == NULL) {
        return 0;
    }
    int n = 0;
    for (const cJSON *c = array->child; c != NULL; c = c->next) {
        n++;
    }
    return n;
}

CJSON_PUBLIC(cJSON *) cJSON_GetArrayItem(const cJSON *array, int index)
{
    if (array == NULL || index < 0) {
        return NULL;
    }
    cJSON *c = array->child;
    while (c != NULL && index > 0) {
        c = c->next;
        index--;
    }
    return c;
}

CJSON_PUBLIC(cJSON *) cJSON_GetObjectItemCaseSensitive(const cJSON * const object, const char * const string)
{
    if (object == NULL || string == NULL) {
        return NULL;
    }
    for (cJSON *c = object->child; c != NULL; c = c->next) {
        if (c->string != NULL && strcmp(c->string, string) == 0) {
            return c;
        }
    }
    return NULL;
}

CJSON_PUBLIC(cJSON_bool) cJSON_IsObject(const cJSON * const item)
{
    return (item != NULL && (item->type & 0xFF) == cJSON_Object) ? 1 : 0;
}

CJSON_PUBLIC(cJSON_bool) cJSON_IsArray(const cJSON * const item)
{
    return (item != NULL && (item->type & 0xFF) == cJSON_Array) ? 1 : 0;
}

CJSON_PUBLIC(cJSON_bool) cJSON_IsNumber(const cJSON * const item)
{
    return (item != NULL && (item->type & 0xFF) == cJSON_Number) ? 1 : 0;
}

CJSON_PUBLIC(cJSON_bool) cJSON_IsString(const cJSON * const item)
{
    return (item != NULL && (item->type & 0xFF) == cJSON_String) ? 1 : 0;
}

CJSON_PUBLIC(cJSON_bool) cJSON_IsNull(const cJSON * const item)
{
    return (item != NULL && (item->type & 0xFF) == cJSON_NULL) ? 1 : 0;
}

CJSON_PUBLIC(cJSON_bool) cJSON_IsBool(const cJSON * const item)
{
    return (item != NULL && ((item->type & (cJSON_True | cJSON_False)) != 0)) ? 1 : 0;
}

CJSON_PUBLIC(cJSON_bool) cJSON_IsTrue(const cJSON * const item)
{
    return (item != NULL && (item->type & 0xFF) == cJSON_True) ? 1 : 0;
}

CJSON_PUBLIC(cJSON_bool) cJSON_IsFalse(const cJSON * const item)
{
    return (item != NULL && (item->type & 0xFF) == cJSON_False) ? 1 : 0;
}

/* ---- Minimal unformatted JSON serializer for protocol wire verification ---- */

typedef struct {
    char *buf;
    size_t cap;
    size_t len;
    int overflow;
} JsonWriter;

static void jw_put_char(JsonWriter *w, char c)
{
    if (w->overflow) {
        return;
    }
    if (w->len + 1U >= w->cap) {
        w->overflow = 1;
        return;
    }
    w->buf[w->len++] = c;
    w->buf[w->len] = '\0';
}

static void jw_put_raw(JsonWriter *w, const char *s)
{
    while (*s != '\0' && !w->overflow) {
        jw_put_char(w, *s++);
    }
}

static void jw_put_string(JsonWriter *w, const char *s)
{
    jw_put_char(w, '"');
    for (; s != NULL && *s != '\0' && !w->overflow; ++s) {
        if (*s == '"' || *s == '\\') {
            jw_put_char(w, '\\');
        }
        jw_put_char(w, *s);
    }
    jw_put_char(w, '"');
}

static void jw_write_item(JsonWriter *w, const cJSON *item)
{
    if (w->overflow || item == NULL) {
        w->overflow = 1;
        return;
    }
    int t = item->type & 0xFF;
    if (t == cJSON_NULL) {
        jw_put_raw(w, "null");
    } else if (t == cJSON_True) {
        jw_put_raw(w, "true");
    } else if (t == cJSON_False) {
        jw_put_raw(w, "false");
    } else if (t == cJSON_String) {
        jw_put_string(w, item->valuestring);
    } else if (t == cJSON_Number) {
        char num_buf[64];
        if (!isfinite(item->valuedouble)) {
            jw_put_raw(w, "null");
        } else if (fabs(item->valuedouble) < 9.0e15 && floor(item->valuedouble) == item->valuedouble) {
            snprintf(num_buf, sizeof(num_buf), "%.0f", item->valuedouble);
            jw_put_raw(w, num_buf);
        } else {
            snprintf(num_buf, sizeof(num_buf), "%.15g", item->valuedouble);
            jw_put_raw(w, num_buf);
        }
    } else if (t == cJSON_Array) {
        jw_put_char(w, '[');
        for (const cJSON *c = item->child; c != NULL; c = c->next) {
            if (c != item->child) {
                jw_put_char(w, ',');
            }
            jw_write_item(w, c);
        }
        jw_put_char(w, ']');
    } else if (t == cJSON_Object) {
        jw_put_char(w, '{');
        for (const cJSON *c = item->child; c != NULL; c = c->next) {
            if (c != item->child) {
                jw_put_char(w, ',');
            }
            jw_put_string(w, c->string);
            jw_put_char(w, ':');
            jw_write_item(w, c);
        }
        jw_put_char(w, '}');
    } else {
        w->overflow = 1;
    }
}

int host_cjson_serialize(const cJSON *item, char *buf, size_t cap)
{
    if (item == NULL || buf == NULL || cap < 2U) {
        return 0;
    }
    JsonWriter w;
    w.buf = buf;
    w.cap = cap;
    w.len = 0U;
    w.overflow = 0;
    buf[0] = '\0';
    jw_write_item(&w, item);
    return w.overflow ? 0 : 1;
}
