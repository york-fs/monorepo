/* Palette, widget helpers and status types shared by every LCD page. */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cm_model.h"
#include "lvgl.h"

/* Approved palette (17/11/2026), same tokens as fw-esp32s3/web/src/style.css. */
#define C_BG 0xF2F3F5
#define C_CARD 0xFFFFFF
#define C_UNKNOWN 0xE3E5E8
#define C_TEXT 0x16191D
#define C_MUTED 0x5F6670
#define C_STALE 0x8A9099
#define C_BORDER 0xD9DCE1
#define C_BLUE 0x1F5FBF  /* selection and focus */
#define C_AMBER 0xA35F00 /* degraded readings */
#define C_RED 0xC62828   /* BMS-reported faults */
#define C_GREEN 0x2E7D32 /* device online (status dot only, always with a word) */

#define UI_W 800
#define UI_HEADER_H 116 /* status bar 64 + banner 52, the same on every page */
#define UI_BODY_H (480 - UI_HEADER_H)

/* Everything the pages show that isn't in the BMS model. */
typedef struct {
    uint32_t can_bitrate;
    bool can_running; /* started and listen-only */
    bool can_receiving;
    bool can_error_passive;
    bool can_bus_off;
    uint32_t can_rx, can_queue_drops, can_fifo_lost, can_rec, can_lec;
    bool replay_active;
    uint32_t replay_frames;
    uint32_t link_rx_errors, link_rx_dropped_lines, link_tx_dropped_lines;
    uint32_t marks;
    const char *fw_version;
    uint32_t fault_pc; /* the previous boot ended in a hard fault here, or 0 */
} ui_status_t;

lv_obj_t *ui_box(lv_obj_t *parent, int x, int y, int w, int h, uint32_t bg);
lv_obj_t *ui_label(lv_obj_t *parent, int x, int y, const lv_font_t *font, uint32_t color, const char *text);
lv_obj_t *ui_card(lv_obj_t *parent, int x, int y, int w, int h, const char *title, lv_obj_t **tag);
void ui_set_color(lv_obj_t *o, uint32_t c);
void ui_set_text(lv_obj_t *o, const char *t);
void ui_set_border(lv_obj_t *o, uint32_t c, int width);
/* Selection/focus: a blue outline outside the border, so the border keeps
 * its state colour (fault red, degraded amber) and nothing inside moves. */
void ui_set_focus(lv_obj_t *o, bool focused);

void ui_show(lv_obj_t *o, bool on);

/* "FAULT: <first flag>", with " +n" when there are more. */
void ui_fmt_fault(char *b, size_t n, uint16_t flags, const char *(*name)(unsigned));

/* Compact age: "42 s", "59m", "23h", "12d" (at most 4 characters + unit). */
void ui_fmt_age(char *b, size_t n, uint32_t age_ms);

/* Sets tag to "", "STALE <age>" or "NO DATA". Returns true when the group is fresh. */
bool ui_quality_tag(lv_obj_t *tag, const cm_rx_t *rx, uint32_t now, uint32_t timeout);

void ui_fmt_mv(char *b, size_t n, uint16_t mv);
void ui_fmt_ma(char *b, size_t n, int32_t ma);
