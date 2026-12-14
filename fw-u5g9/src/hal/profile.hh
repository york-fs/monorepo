/* Run-time measurements for soak tests: the DWT cycle counter and the main
 * stack high-water mark. Interrupts share the main stack, so the mark
 * includes their use. */
#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
/* Start the cycle counter and fill the unused main stack with a pattern.
 * Call once, early in start-up. Stack used before this call is not seen. */
void profile_start(void);
/* Free-running core cycles. Differences wrap safely for up to ~26 s. */
uint32_t profile_cycles(void);
/* Cycles to microseconds at the current core clock. */
uint32_t profile_us(uint32_t cycles);
/* Deepest main stack use since profile_start, and the reserved size, in bytes. */
uint32_t profile_stack_peak(void);
uint32_t profile_stack_size(void);
#ifdef __cplusplus
}
#endif
