/* Start-up animation in front of a firmware that is already running. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "lvgl.h"

/* Play the York Formula Student logo animation on the active screen, then
 * fade to `main_screen` (built beforehand, kept up to date meanwhile).
 * With play = false, `main_screen` is shown at once. */
void boot_screen_start(lv_obj_t *main_screen, bool play);

/* Call every main-loop pass. Returns true once, on the pass where the main
 * screen has fully taken over (after the animation, hold and fade). */
bool boot_screen_poll(uint32_t now_ms);

/* True from start until the main screen has taken over. */
bool boot_screen_active(void);

/* Show the main screen now (a button press during the animation). */
void boot_screen_skip(void);

/* How the last boot ended: true if a button press cut it short. */
bool boot_screen_was_skipped(void);
