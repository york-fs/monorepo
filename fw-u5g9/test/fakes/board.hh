/* Host stand-in for src/board.h: only the time source the SD and file code use. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
uint32_t uptime_ms(void);
#ifdef __cplusplus
}
#endif
