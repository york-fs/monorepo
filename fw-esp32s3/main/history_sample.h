#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "cm_pack.h"

/* CMH1 little-endian wire layout. Values are meaningful only at quality 2.
 * Quality is stored separately for voltage, current, cell and balancer temperatures. */
typedef struct {
    uint32_t generation, uptime_ms;
    int32_t positive_ma, negative_ma;
    uint16_t low_mv, high_mv;
    int8_t cool_cell, hot_cell, hot_balancer;
    uint8_t voltage_q, current_q, cell_q, balancer_q;
    uint8_t cells_seen, balancers_seen, replay;
    uint16_t segment_faults;
    uint32_t sequence;
    uint16_t charger_dv, charger_da, tractive_v, bms_flags, pre_flags, session;
    uint16_t balance[CM_PACK_FITTED_SEGMENTS]; /* UINT16_MAX if summary unavailable */
    uint8_t phase, charger_q, pre_q, charger_flags, status_q, recording; /* phase = state + 1, zero unknown */
} history_sample_t;

_Static_assert(sizeof(history_sample_t) == 64, "CMH1 record size");
_Static_assert(offsetof(history_sample_t, voltage_q) == 23 && offsetof(history_sample_t, sequence) == 32,
               "CMH1 wire offsets");
#define CHANNELS (CM_PACK_FITTED_SEGMENTS * CM_PACK_CELLS)
typedef struct {
    uint16_t mv[CHANNELS];
    int8_t temp[CHANNELS];
} detail_t;
_Static_assert(CM_PACK_CELLS == CM_PACK_CELL_THERMS, "detail channel layout");
bool history_decode(const char *json, history_sample_t *sample, detail_t *detail);
