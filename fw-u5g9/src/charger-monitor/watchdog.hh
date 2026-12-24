/* Independent watchdog (IWDG): resets the board if the main loop stops. */
#pragma once

#include <stdint.h>

/* Record why the MCU last reset (read once at boot, then the flags are cleared). */
void watchdog_capture_reset_cause(void);
/* "watchdog", "power-on", "reset pin", "software", "low-power" or "other". */
const char *watchdog_reset_cause(void);
/* The name for a set of hal/iwdg.h RESET_FLAG_* bits, most specific first. */
const char *watchdog_cause_name(uint32_t flags);

/* Reload the counter. Called every main-loop pass and per SD block transfer. */
void watchdog_kick(void);

/* Set to 1 from the debugger to hang the main loop and prove a reset (bench test). */
extern "C" volatile uint32_t g_watchdog_test_hang;
