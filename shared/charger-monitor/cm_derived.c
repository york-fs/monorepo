#include "cm_derived.h"

#include <stdio.h>
#include <string.h>

#include "cm_pack.h"

static unsigned popcount16(uint16_t v)
{
    unsigned n = 0;
    while (v) {
        v &= (uint16_t)(v - 1u);
        n++;
    }
    return n;
}

void cm_overview(const cm_model_t *m, uint32_t now, cm_overview_t *o)
{
    memset(o, 0, sizeof(*o));
    const uint16_t fitted_cells = (uint16_t)((1u << CM_PACK_CELLS) - 1u);

    for (unsigned s = 0; s < CM_PACK_FITTED_SEGMENTS; s++) {
        const cm_segment_t *g = &m->seg[s];

        const bool summary_fresh = cm_quality(&g->summary_rx, now, CM_TIMEOUT_SEGMENT_MS) == CM_Q_FRESH;
        if (summary_fresh) {
            if (!(g->flags & (1u << CM_SF_DISCONNECTED)))
                o->segments_reporting++;
            o->degraded_cells += (uint16_t)popcount16(g->degraded & fitted_cells);
            o->balancing_cells += (uint16_t)popcount16(g->balance & fitted_cells);
            if (g->flags)
                o->faulted_segments_mask |= (uint8_t)(1u << s);
        }

        bool all_temp_fresh = true;
        for (unsigned grp = 0; grp < CM_SEG_TEMP_GROUPS; grp++) {
            if (cm_quality(&g->temp_rx[grp], now, CM_TIMEOUT_SEGMENT_MS) != CM_Q_FRESH) {
                all_temp_fresh = false;
                continue;
            }
            for (unsigned i = 0; i < 8; i++) {
                const unsigned ch = grp * 8u + i;
                const int8_t t = g->therm_c[ch];
                /* Cell sensors only: ch4..17. ch18..23 aren't fitted on this pack. */
                if (ch < CM_SEG_BAL_THERMS || ch >= CM_SEG_BAL_THERMS + CM_PACK_CELL_THERMS || t == CM_TEMP_NONE)
                    continue;
                if (!o->hottest_valid || t > o->hottest_c) {
                    o->hottest_valid = true;
                    o->hottest_c = t;
                    o->hottest_seg = (uint8_t)s;
                    o->hottest_channel = (uint8_t)ch;
                }
            }
        }
        if (all_temp_fresh)
            o->temp_segments++;
    }
}

/* Counts every item, even one that no longer fits in buf. */
static void append(char *buf, unsigned size, unsigned *n, const char *text)
{
    const unsigned len = (unsigned)strlen(buf);
    if (len + 1u < size)
        snprintf(buf + len, size - len, "%s%s", *n ? "; " : "", text);
    (*n)++;
}

unsigned cm_fault_text(const cm_model_t *m, uint32_t now, char *buf, unsigned size)
{
    unsigned n = 0;
    char item[64];
    if (!size)
        return 0;
    buf[0] = '\0';
    /* No fresh BMS status: the fault state is unknown, not "none". */
    if (cm_quality(&m->bms_status_rx, now, CM_TIMEOUT_FAST_MS) != CM_Q_FRESH)
        return 0;

    for (unsigned b = 0; b < CM_MF_COUNT; b++) {
        /* SegmentError is the summary of the per-segment flags listed below. */
        if (b == CM_MF_SEGMENT_ERROR || !(m->bms_flags & (1u << b)))
            continue;
        append(buf, size, &n, cm_bms_master_flag_name(b));
    }
    for (unsigned s = 0; s < CM_PACK_FITTED_SEGMENTS; s++) {
        const cm_segment_t *g = &m->seg[s];
        if (cm_quality(&g->summary_rx, now, CM_TIMEOUT_SEGMENT_MS) != CM_Q_FRESH)
            continue;
        for (unsigned b = 0; b < CM_SF_COUNT; b++) {
            if (!(g->flags & (1u << b)))
                continue;
            snprintf(item, sizeof item, "Seg %c: %s", 'A' + s, cm_bms_segment_flag_name(b));
            append(buf, size, &n, item);
        }
    }
    if (n == 0 && (m->bms_flags & (1u << CM_MF_SEGMENT_ERROR)))
        append(buf, size, &n, "Segment error (segment detail not fresh)");
    return n;
}

uint16_t cm_pre_faults(const cm_model_t *m, uint32_t now)
{
    if (cm_quality(&m->pre_rx, now, CM_TIMEOUT_FAST_MS) != CM_Q_FRESH)
        return 0;
    uint16_t faults = m->pre_flags & CM_PRE_FAULT_MASK;
    if (cm_quality(&m->bms_charging_rx, now, CM_PRE_CHARGING_GRACE_MS) == CM_Q_FRESH)
        faults &= (uint16_t)~CM_PRE_CHARGING_FLAGS;
    return faults;
}
