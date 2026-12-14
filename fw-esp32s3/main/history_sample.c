/* Read the compact, whitespace-free J1 v1 grammar emitted by cm_wire.c.
 * Process numeric arrays in place so a snapshot needs no JSON tree on the heap. */
#include "history.h"
#include "cm_pack.h"
#include <limits.h>
#include <stdlib.h>
#include <string.h>

static const char *field(const char *json, const char *key)
{
    const char *p = strstr(json, key);
    return p ? p + strlen(key) : NULL;
}

/* INT64_MIN represents a J1 null. All wire integers fit in signed 64 bits. */
static bool numbers(const char **cursor, int64_t *values, size_t count)
{
    const char *p = *cursor;
    if (!p || *p++ != '[') return false;
    for (size_t i = 0; i < count; i++) {
        if (i && *p++ != ',') return false;
        if (strncmp(p, "null", 4) == 0) {
            values[i] = INT64_MIN;
            p += 4;
        } else {
            char *end;
            values[i] = strtoll(p, &end, 10);
            if (end == p) return false;
            p = end;
        }
    }
    if (*p++ != ']') return false;
    *cursor = p;
    return true;
}

static bool temperatures(const char *p, history_sample_t *s)
{
    int64_t q[6], values[24];
    for (int seg = 0; seg < CM_PACK_FITTED_SEGMENTS; seg++) {
        /* Segment prefix, voltage group quality, temperature group quality,
         * cell voltages, thermistor channels (see docs/link-protocol.md). */
        if (!p || *p++ != '[') return false;
        const char *voltage_q = strchr(p, '[');
        if (!voltage_q || !(p = strchr(voltage_q, ']')) || *++p != ',') return false;
        p++;
        if (!numbers(&p, q, 6) || *p++ != ',' || *p++ != '[') return false;
        p = strchr(p, ']');
        if (!p || *++p != ',') return false;
        p++;
        if (!numbers(&p, values, 24) || *p++ != ']' || *p++ != ',') return false;
        for (int ch = 0; ch < 4 + CM_PACK_CELL_THERMS; ch++) {
            const int64_t quality = q[2 * (ch / 8)], value = values[ch];
            if (quality < 0 || quality > 2) return false;
            if (value == INT64_MIN || quality == 0) continue;
            if (value < INT8_MIN || value > INT8_MAX) return false;
            uint8_t *out_q = ch < 4 ? &s->balancer_q : &s->cell_q;
            if (quality > *out_q) *out_q = quality;
            if (quality != 2) continue;
            if (ch < 4) {
                if (!s->balancers_seen || value > s->hot_balancer) s->hot_balancer = value;
                s->balancers_seen++;
            } else {
                if (!s->cells_seen || value < s->cool_cell) s->cool_cell = value;
                if (!s->cells_seen || value > s->hot_cell) s->hot_cell = value;
                s->cells_seen++;
            }
        }
    }
    return true;
}

bool history_decode(const char *json, history_sample_t *s)
{
    const char *time = field(json, "\"t\":");
    if (!time || strncmp(json, "{\"v\":1,", 7) != 0) return false;
    char *end;
    const int64_t ms = strtoll(time, &end, 10);
    if (end == time || *end != ',' || ms < 0 || ms > UINT32_MAX) return false;
    *s = (history_sample_t){ .uptime_ms = ms, .replay = strstr(json, "\"src\":\"replay\"") != NULL };
    int64_t a[6];
    const char *p = field(json, "\"cur\":");
    if (!numbers(&p, a, 4) || a[0] < 0 || a[0] > 2) return false;
    if (a[2] != INT64_MIN && a[3] != INT64_MIN) {
        if (a[2] < INT32_MIN || a[2] > INT32_MAX || a[3] < INT32_MIN || a[3] > INT32_MAX) return false;
        s->current_q = a[0];
        s->positive_ma = a[2];
        s->negative_ma = a[3];
    }
    p = field(json, "\"sum\":");
    if (!numbers(&p, a, 6) || a[0] < 0 || a[0] > 2) return false;
    if (a[2] != INT64_MIN && a[3] != INT64_MIN) {
        if (a[2] < 0 || a[3] < a[2] || a[3] > UINT16_MAX) return false;
        s->voltage_q = a[0];
        s->low_mv = a[2];
        s->high_mv = a[3];
    }
    return temperatures(field(json, "\"seg\":["), s);
}
