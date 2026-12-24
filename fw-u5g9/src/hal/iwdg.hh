/* Independent watchdog (IWDG, LSI 32 kHz) and the reset flags in RCC->CSR,
 * for C callers that must not include the device header. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
#define IWDG_TIMEOUT_MS 8000u /* 8 ms (LSI / 256) steps, at most 32.768 s */

/* Starts the IWDG, frozen while a debugger halts the core. Needs no tick. Once
 * started it can't be stopped until the next reset. */
void iwdg_start(void);
/* Reload the counter. */
void iwdg_kick(void);

/* Reset flags as portable bits. The pin flag is also set by internal resets,
 * because they drive NRST. */
#define RESET_FLAG_WATCHDOG (1u << 0)
#define RESET_FLAG_LOW_POWER (1u << 1)
#define RESET_FLAG_SOFTWARE (1u << 2)
#define RESET_FLAG_BROWNOUT (1u << 3)
#define RESET_FLAG_PIN (1u << 4)
/* Reads the reset flags of the last reset and clears them in RCC. */
uint32_t reset_flags_take(void);
#ifdef __cplusplus
}
#endif
