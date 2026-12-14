/* Page bodies. Each draws inside a UI_W x UI_BODY_H container under the header. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "cm_model.h"
#include "lvgl.h"
#include "ui.hh"
#include "ui_common.hh"

void ui_overview_create(lv_obj_t *body);
void ui_overview_update(const cm_model_t *m, uint32_t now);

void ui_pack_create(lv_obj_t *body);
void ui_pack_update(const cm_model_t *m, uint32_t now, unsigned selected);

void ui_segment_create(lv_obj_t *body);
void ui_segment_update(const cm_model_t *m, uint32_t now, unsigned seg, unsigned side);

void ui_diag_create(lv_obj_t *body);
void ui_diag_update(const cm_model_t *m, uint32_t now, const ui_status_t *st);
/* Right knob scrolls both columns. Returns true if the event was used. */
bool ui_diag_event(ui_event_t ev);
void ui_diag_reset_scroll(void);

void ui_settings_create(lv_obj_t *body);
void ui_settings_update(uint32_t now);
/* Returns true if the event was used by the Settings page. */
bool ui_settings_event(ui_event_t ev, uint32_t now);
/* Leaving the Settings page: cancels an open Format question. */
void ui_settings_on_leave(void);
/* The user confirmed Format: the main loop runs it (it blocks) and reports back. */
bool ui_settings_take_format_request(void);
void ui_settings_format_done(bool ok);
