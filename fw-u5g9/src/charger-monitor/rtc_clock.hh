/* Wall clock on the RTC (LSE). Set from a browser's clock over the link
 * ("T,<unix ms>"). Without a coin cell the time is lost at power-off, so it is
 * only trusted after a set since the last power-up. */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Sets the RTC if it isn't valid or is more than 2 s out. Returns true if it set it. */
bool rtc_clock_set_unix_ms(uint64_t unix_ms);

bool rtc_clock_valid(void);

/* Unix seconds (UTC); 0 if not valid. */
uint32_t rtc_clock_unix(void);

/* "2026-11-17T17:20:05Z", or "" if not valid. */
void rtc_clock_iso(char *buf, size_t size);
