/*
 * Values derived from the live model for the Overview. Every derived value
 * says how much of the pack it covers, so partial data is never presented as
 * the whole pack.
 */
#ifndef CM_DERIVED_H
#define CM_DERIVED_H

#include <stdbool.h>
#include <stdint.h>

#include "cm_model.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* Fitted segments whose 0x250 summary is fresh and not flagged Disconnected. */
    uint8_t segments_reporting;

    /* Hottest cell thermistor (balancer channels excluded) across fitted
     * segments, using only fresh temperature groups. */
    bool hottest_valid;
    int8_t hottest_c;
    uint8_t hottest_seg;     /* 0 = A */
    uint8_t hottest_channel; /* BMS thermistor index */
    uint8_t temp_segments;   /* fitted segments with every temperature group fresh */

    /* From fresh segment summaries of fitted segments. */
    uint16_t degraded_cells;
    uint16_t balancing_cells;
    uint8_t faulted_segments_mask; /* bit n = segment n has BMS segment flags set */
} cm_overview_t;

void cm_overview(const cm_model_t *m, uint32_t now_ms, cm_overview_t *out);

/* Human-readable BMS fault list ("Overtemperature; Seg C: Overvoltage ...")
 * from master flags and fresh fitted segment flags. Returns the number of
 * active fault items, including any that didn't fit in buf. Returns 0 when
 * BMS status isn't fresh: callers must show "unknown", not "no faults". */
unsigned cm_fault_text(const cm_model_t *m, uint32_t now_ms, char *buf, unsigned size);

/* Precharge flags (enum cm_pre_flag bits) that are faults, leaving out those
 * expected while charging. 0 when its status isn't fresh: show "unknown". */
uint16_t cm_pre_faults(const cm_model_t *m, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif
