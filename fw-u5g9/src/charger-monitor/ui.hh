/* LCD user interface: shared header, four pages and encoder/button navigation. */
#pragma once

#include <stdint.h>

#include "cm_model.h"
#include "ui_common.hh"

#include "input.hh"

/* Builds the UI on its own screen; it is shown by boot_screen_start(). */
void ui_create(void);
lv_obj_t *ui_screen(void);
void ui_update(const cm_model_t *m, uint32_t now_ms, const ui_status_t *st);
void ui_event(ui_event_t ev, uint32_t now_ms);
