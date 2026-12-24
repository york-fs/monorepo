#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
uint32_t sdmmc_init(void);
bool sdmmc_ready(void);
bool sdmmc_read(uint32_t sector, uint8_t *data);
bool sdmmc_write(uint32_t sector, const uint8_t *data);
/* After a failed transfer: resets the controller, never the card. True if the
 * same card is ready for the block to be tried again. */
bool sdmmc_recover(void);
#ifdef __cplusplus
}
#endif
