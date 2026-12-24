/*
 * STM32 -> ESP32 live snapshot line, version 1.
 *
 *   J1,<crc32 of json, 8 hex digits>,<json>\n
 *
 * CRC-32 is the standard (zlib/IEEE) one. The JSON is compact; the browser
 * expands it (fw-esp32s3/web/src/telemetry/wire.ts). Quality codes: 0 missing,
 * 1 stale, 2 fresh. Ages in ms, -1 when never received. Absent readings
 * (BMS sentinels, or nothing received yet) are null.
 *
 * {"v":1,"t":<uptime ms>,"src":"can"|"replay",
 *  "can":[bitrate,receiving,error_passive,bus_off],
 *  "rec":[state,session,rtc_valid],   state: 0 no card, 1 card error, 2 waiting for BMS,
 *                                            3 recording, 4 formatting (logger.h log_state_t)
 *  "st":[q,age,flags,i2c_errors],
 *  "cur":[q,age,hv_pos_ma,hv_neg_ma],
 *  "sum":[q,age,min_mv,max_mv,min_c,max_c],
 *  "chg":[q,age,state],
 *  "pre":[q,age,precharge_v,tractive_v,flags,relays,state],
 *  "elc":[q,age,out_dv,out_da,flags],  Elcon charger: output 0.1 V and 0.1 A, status bits
 *                                       (added 18/11/2026; readers treat it as optional)
 *  "seg":[ per drawn segment A-F:
 *     [q,age,flags,degraded,balance,[q,age x4 voltage groups],[q,age x3 temp groups],
 *      [16 cell mV],[24 thermistor C]] ],
 *  "pf":precharge fault bits,          cm_pre_faults(), optional for readers
 *  "fw":"STM32 firmware version"}      optional for readers
 */
#ifndef CM_WIRE_H
#define CM_WIRE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cm_model.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t can_bitrate;
    bool can_receiving, can_error_passive, can_bus_off;
    bool replay; /* frames are coming from the PC replay, not the CAN bus */
    uint8_t rec_state;
    uint32_t session;
    bool rtc_valid;
    const char *fw_version; /* JSON-safe */
} cm_wire_status_t;

uint32_t cm_crc32(const void *data, size_t len);

/* Writes the full line including the trailing newline. Returns its length,
 * or 0 if it doesn't fit in size. */
size_t cm_wire_snapshot(const cm_model_t *m, uint32_t now_ms, const cm_wire_status_t *st, char *buf, size_t size);

#ifdef __cplusplus
}
#endif

#endif
