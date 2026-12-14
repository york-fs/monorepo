/* Time contract for common code (HAL, display, input, shared).
 *
 * Each executable has exactly one tick owner, normally its board file: the
 * charger monitor's SysTick in charger-monitor/board.cc, a FreeRTOS build its
 * kernel tick. That owner implements uptime_ms(). Common code never sets up
 * SysTick or assumes its priority.
 *
 * - uptime_ms() counts milliseconds since the tick started and wraps after
 *   2^32 ms (about 49.7 days).
 * - Compare times only through their difference, never as absolute values:
 *   unsigned for elapsed time, `uptime_ms() - start >= timeout_ms`, or a
 *   signed cast for deadlines, `(int32_t)(now - deadline) >= 0`.
 * - Bounded waits (hal::wait and the drivers using it) need the tick to be
 *   running. Code that runs before it starts, such as hal::clock_init, uses
 *   bounded loop counts instead. */
#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
uint32_t uptime_ms(void);
#ifdef __cplusplus
}
#endif
