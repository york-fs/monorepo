#include "cm_wire.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "cm_derived.h"
#include "cm_pack.h"

uint32_t cm_crc32(const void *data, size_t len)
{
    const uint8_t *p = data;
    uint32_t crc = 0xFFFFFFFFu;
    while (len--) {
        crc ^= *p++;
        for (int k = 0; k < 8; k++)
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

typedef struct {
    char *buf;
    size_t size, len;
    bool overflow;
} out_t;

#if defined(__GNUC__)
static void put(out_t *o, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
#endif
static void put(out_t *o, const char *fmt, ...)
{
    if (o->overflow)
        return;
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(o->buf + o->len, o->size - o->len, fmt, ap);
    va_end(ap);
    if (n < 0 || (size_t)n >= o->size - o->len)
        o->overflow = true;
    else
        o->len += (size_t)n;
}

static void rx(out_t *o, const cm_rx_t *r, uint32_t now, uint32_t timeout)
{
    const cm_quality_t q = cm_quality(r, now, timeout);
    if (q == CM_Q_MISSING)
        put(o, "0,-1");
    else
        put(o, "%d,%lu", q == CM_Q_FRESH ? 2 : 1, (unsigned long)cm_age_ms(r, now));
}

size_t cm_wire_snapshot(const cm_model_t *m, uint32_t now, const cm_wire_status_t *st, char *buf, size_t size)
{
    /* JSON goes after a fixed-width "J1,XXXXXXXX," prefix, filled in at the end. */
    enum { PREFIX = 12 };
    if (size < PREFIX + 2)
        return 0;
    out_t o = { buf + PREFIX, size - PREFIX - 1, 0, false }; /* keep 1 byte for '\n' */

    put(&o, "{\"v\":1,\"t\":%lu,\"src\":\"%s\",\"can\":[%lu,%d,%d,%d],\"rec\":[%u,%lu,%d]", (unsigned long)now,
        st->replay ? "replay" : "can", (unsigned long)st->can_bitrate, st->can_receiving, st->can_error_passive,
        st->can_bus_off, st->rec_state, (unsigned long)st->session, st->rtc_valid);

    put(&o, ",\"st\":[");
    rx(&o, &m->bms_status_rx, now, CM_TIMEOUT_FAST_MS);
    put(&o, ",%u,%lu]", m->bms_flags, (unsigned long)m->bms_i2c_errors);

    put(&o, ",\"cur\":[");
    rx(&o, &m->bms_current_rx, now, CM_TIMEOUT_FAST_MS);
    if (m->bms_current_rx.count)
        put(&o, ",%ld,%ld]", (long)m->current_pos_ma, (long)m->current_neg_ma);
    else
        put(&o, ",null,null]");

    put(&o, ",\"sum\":[");
    rx(&o, &m->bms_summary_rx, now, CM_TIMEOUT_FAST_MS);
    if (m->bms_summary_rx.count && m->min_cell_mv <= m->max_cell_mv)
        put(&o, ",%u,%u", m->min_cell_mv, m->max_cell_mv);
    else
        put(&o, ",null,null");
    if (m->bms_summary_rx.count && m->min_temp_c <= m->max_temp_c)
        put(&o, ",%d,%d]", m->min_temp_c, m->max_temp_c);
    else
        put(&o, ",null,null]");

    put(&o, ",\"chg\":[");
    rx(&o, &m->bms_charge_rx, now, CM_TIMEOUT_CHARGE_MS);
    if (m->bms_charge_rx.count)
        put(&o, ",%u]", m->charge_state);
    else
        put(&o, ",null]");

    put(&o, ",\"pre\":[");
    rx(&o, &m->pre_rx, now, CM_TIMEOUT_FAST_MS);
    if (m->pre_rx.count)
        put(&o, ",%u,%u,%u,%u,%u]", m->pre_precharge_v, m->pre_tractive_v, m->pre_flags, m->pre_relays,
            m->pre_state);
    else
        put(&o, ",null,null,0,0,null]");

    put(&o, ",\"elc\":[");
    rx(&o, &m->elcon_rx, now, CM_TIMEOUT_ELCON_MS);
    if (m->elcon_rx.count)
        put(&o, ",%u,%u,%u]", m->elcon_out_dv, m->elcon_out_da, m->elcon_flags);
    else
        put(&o, ",null,null,0]");

    put(&o, ",\"seg\":[");
    for (unsigned s = 0; s < CM_PACK_DRAWN_SEGMENTS; s++) {
        const cm_segment_t *g = &m->seg[s];
        put(&o, "%s[", s ? "," : "");
        rx(&o, &g->summary_rx, now, CM_TIMEOUT_SEGMENT_MS);
        put(&o, ",%u,%u,%u,[", g->flags, g->degraded, g->balance);
        for (unsigned i = 0; i < CM_SEG_VOLT_GROUPS; i++) {
            put(&o, "%s", i ? "," : "");
            rx(&o, &g->volt_rx[i], now, CM_TIMEOUT_SEGMENT_MS);
        }
        put(&o, "],[");
        for (unsigned i = 0; i < CM_SEG_TEMP_GROUPS; i++) {
            put(&o, "%s", i ? "," : "");
            rx(&o, &g->temp_rx[i], now, CM_TIMEOUT_SEGMENT_MS);
        }
        put(&o, "],[");
        for (unsigned c = 0; c < CM_SEG_CELLS; c++) {
            if (g->cell_mv[c] == CM_MV_NONE)
                put(&o, "%snull", c ? "," : "");
            else
                put(&o, "%s%u", c ? "," : "", g->cell_mv[c]);
        }
        put(&o, "],[");
        for (unsigned t = 0; t < CM_SEG_THERMS; t++) {
            if (g->therm_c[t] == CM_TEMP_NONE)
                put(&o, "%snull", t ? "," : "");
            else
                put(&o, "%s%d", t ? "," : "", g->therm_c[t]);
        }
        put(&o, "]]");
    }
    put(&o, "],\"pf\":%u,\"fw\":\"%s\"}", cm_pre_faults(m, now), st->fw_version);
    if (o.overflow)
        return 0;

    char prefix[PREFIX + 1];
    snprintf(prefix, sizeof prefix, "J1,%08lX,", (unsigned long)cm_crc32(buf + PREFIX, o.len));
    memcpy(buf, prefix, PREFIX);
    buf[PREFIX + o.len] = '\n';
    return PREFIX + o.len + 1;
}
