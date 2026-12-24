/*
 * Session recording to microSD (schema: docs/charger-monitor/log-format.md, cm-log v1).
 *
 * Policy (Finn, 17/11/2026):
 *   - a session starts at the first fresh BMS status;
 *   - it closes cleanly after 5 minutes with no fresh BMS status (missing
 *     charge-state frames alone never close it); the next BMS data starts a new one;
 *   - power loss leaves a readable file without a close record = incomplete;
 *   - a snapshot row every second, event rows as things change, Marks;
 *   - raw CAN companion file only when enabled in Settings (default off);
 *   - when the card is nearly full, the oldest completed session (.CSV and
 *     .CAN) is deleted to make room, never the open one or one being downloaded.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "cm_model.h"

typedef enum {
    LOG_NO_CARD,
    LOG_CARD_ERROR,
    LOG_WAITING, /* card ready, waiting for BMS data */
    LOG_RECORDING,
    LOG_FORMATTING,
    LOG_CARD_FULL, /* no room even after deleting old sessions: not recording */
} log_state_t;

typedef struct {
    log_state_t state;
    uint32_t session;    /* number of the open (or last) session, 0 if none */
    uint32_t records;    /* lines written this session */
    uint32_t dropped;    /* records dropped this session (buffer full) */
    uint32_t can_frames; /* raw frames captured this session */
    uint32_t can_dropped;
    bool raw_can; /* raw capture active in this session */
} log_status_t;

/* Call from the main loop with the live model. Never blocks for long except
 * while the card is written (bounded chunks) or formatted. */
void logger_poll(const cm_model_t *m, uint32_t now_ms, bool replay);

/* A real CAN frame for the raw companion file (ignored unless capturing). */
void logger_can_frame(const cm_frame_t *f);

/* Physical Mark button. Returns the mark number, or 0 if no session is open. */
uint32_t logger_mark(uint32_t now_ms);

/* The RTC was set from a browser while recording. */
void logger_rtc_set(uint32_t now_ms);

/* Closes any session and stops recording. The state reads LOG_FORMATTING from
 * here on, so the LCD and web can show it before logger_format() blocks. */
void logger_prepare_format(uint32_t now_ms);

/* Formats the card. Returns true on success. */
bool logger_format(void);

/* Session number of a session file name ("S0012.CSV" / "S0012.CAN"), else 0. */
uint32_t logger_session_of(const char *name);

const log_status_t *logger_status(void);
