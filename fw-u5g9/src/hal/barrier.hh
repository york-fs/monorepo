/* Data memory barrier for rings shared between an interrupt and the main loop,
 * usable from C without the device header. On the target it is the same
 * instruction as CMSIS __DMB(). Host tests are single-threaded. */
#pragma once

#if defined(__GNUC__) && defined(__arm__)
#define hal_dmb() __asm volatile("dmb 0xF" ::: "memory")
#else
#define hal_dmb() ((void)0)
#endif
