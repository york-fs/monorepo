/* Read the compact, whitespace-free J1 v1 grammar emitted by cm_wire.c.
 * Process numeric arrays in place so a snapshot needs no JSON tree on the heap. */
#include "history_sample.h"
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

static bool segments(const char *p, history_sample_t *s, detail_t *detail)
{
    int64_t q[6], values[24];
    for (int seg = 0; seg < CM_PACK_FITTED_SEGMENTS; seg++) {
        int64_t summary[5], vq[8], mv[16];
        if (!p || *p++ != '[') return false;
        for (int k = 0; k < 5; ++k) {
            char *end;
            summary[k] = strtoll(p, &end, 10);
            if (end == p || *end != ',') return false;
            p = end + 1;
        }
        if (summary[0] == 2) {
            s->segment_faults |= summary[2];
            s->balance[seg] = summary[4] & ((1u << CM_PACK_CELLS) - 1);
        } else s->balance[seg] = UINT16_MAX;
        if (!numbers(&p, vq, 8) || *p++ != ',' || !numbers(&p, q, 6) || *p++ != ',' ||
            !numbers(&p, mv, 16) || *p++ != ',') return false;
        for (int c = 0; c < CM_PACK_CELLS; ++c) {
            if (vq[2*(c/4)] == 2 && mv[c] >= 0 && mv[c] < UINT16_MAX)
                detail->mv[seg * CM_PACK_CELLS + c] = mv[c];
        }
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
                detail->temp[seg * CM_PACK_CELL_THERMS + ch - 4] = value;
                if (!s->cells_seen || value < s->cool_cell) s->cool_cell = value;
                if (!s->cells_seen || value > s->hot_cell) s->hot_cell = value;
                s->cells_seen++;
            }
        }
    }
    return true;
}

bool history_decode(const char *json, history_sample_t *s, detail_t *detail)
{
    const char *time = field(json, "\"t\":");
    if (!time || strncmp(json, "{\"v\":1,", 7) != 0) return false;
    char *end;
    const int64_t ms = strtoll(time, &end, 10);
    if (end == time || *end != ',' || ms < 0 || ms > UINT32_MAX) return false;
    *s = (history_sample_t){ .uptime_ms = ms, .replay = strstr(json, "\"src\":\"replay\"") != NULL };
    memset(detail->mv, 0xff, sizeof detail->mv);
    memset(detail->temp, 0x80, sizeof detail->temp);
    int64_t a[7];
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
    p = field(json, "\"rec\":");
    if (numbers(&p, a, 3)) { s->recording = a[0]; s->session = a[1]; }
    p = field(json, "\"chg\":");
    if (numbers(&p, a, 3) && a[0] == 2 && a[2] >= 0 && a[2] <= 2) s->phase = a[2]+1;
    p = field(json, "\"st\":");
    if (numbers(&p, a, 4)) { s->status_q = a[0]; if (a[0] == 2) s->bms_flags = a[2]; }
    p = field(json, "\"elc\":");
    if (numbers(&p, a, 5) && a[2] != INT64_MIN && a[3] != INT64_MIN) {
        s->charger_q = a[0]; s->charger_dv = a[2]; s->charger_da = a[3];
        if (a[0] == 2) s->charger_flags = a[4];
    }
    p = field(json, "\"pre\":");
    if (numbers(&p, a, 7) && a[3] != INT64_MIN) {
        s->pre_q = a[0]; s->tractive_v = a[3];
        if (a[0] == 2) s->pre_flags = a[4];
    }
    return segments(field(json, "\"seg\":["), s, detail);
}
