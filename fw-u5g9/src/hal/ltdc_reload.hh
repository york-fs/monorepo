/* LTDC shadow-register reload, for C callers without the device header.
 * hal::ltdc::swap() requests a framebuffer change at the next vertical blank;
 * until the reload completes the panel still scans the previous buffer. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
/* A requested swap has not been latched yet (VBR still set). */
bool ltdc_reload_pending(void);
/* Waits until the pending swap is latched. False if it took longer than
 * timeout_ms: the LTDC is not running, so the reload will never come. */
bool ltdc_wait_reload(uint32_t timeout_ms);
#ifdef __cplusplus
}
#endif
