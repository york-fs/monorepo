/* microSD card: detection (by trying to mount; no card-detect line), mount,
 * free space and format. The STM32 is the only reader/writer of the card. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SD_NO_CARD, /* nothing answered */
    SD_READY,   /* mounted */
    SD_ERROR,   /* card answered but the filesystem couldn't be used, or a write failed */
} sd_state_t;

typedef struct {
    sd_state_t state;
    uint64_t total_bytes, free_bytes;
    bool free_known; /* false while free space is still being counted after mount */
    bool exfat;
    int last_fresult; /* FatFs FRESULT of the last failure, 0 if none */
} sd_info_t;

/* Call from the main loop. Retries every 2 s while there is no usable card. */
void sd_card_poll(uint32_t now_ms);

const sd_info_t *sd_card_info(void);

/* A write failed: drop the mount and retry detection. */
void sd_card_fault(int fresult);

/* Recompute free space (cheap after the first call). */
void sd_card_refresh_free(void);

/* Erase and recreate the filesystem (FAT32, or exFAT above 32 GB). Blocks for
 * several seconds. The caller must have closed all files. */
bool sd_card_format(void);
