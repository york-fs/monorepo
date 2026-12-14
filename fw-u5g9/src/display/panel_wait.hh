/* Waiting for the panel to take a new framebuffer before LVGL draws again. */
#pragma once

#include <stdint.h>

/* Normally the LTDC latches a swap within one frame (15.7 ms). */
#define PANEL_RELOAD_TIMEOUT_MS 50u

/* Returns once the last swap is on the panel, so LVGL never draws into the
 * buffer being scanned. If the LTDC has stopped (no reload within the
 * timeout) it counts a stall and stops waiting until the LTDC latches a swap
 * again: nothing is visible then, and CAN, logging and the link keep running
 * instead of the main loop hanging until the watchdog resets the board. */
void panel_wait_reload(void);

/* Swaps the LTDC failed to latch within the timeout, since boot. */
uint32_t panel_reload_timeouts(void);
