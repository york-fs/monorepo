/* Independent watchdog (IWDG, LSI 32 kHz) and the reset flags in RCC->CSR,
 * for C callers that must not include the device header. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
/* Freezes the IWDG while a debugger halts the core, then starts it with the
 * timeout rounded down to whole 8 ms counts (LSI / 256). Once started it
 * can't be stopped until the next reset. False if the timeout is out of
 * range (8 ms to 32.768 s) or the new values didn't reach the IWDG in time. */
bool iwdg_start(uint32_t timeout_ms);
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
