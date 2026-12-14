#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_timer.h"

typedef struct {
    uint32_t snapshots_ok;
    uint32_t snapshots_bad; /* CRC or format error */
    int64_t last_snapshot_us;
    uint32_t uart_errors, uart_overflows, long_lines;
    char monitor_version[32];
} link_stats_t;

void link_start(void);

/* Send bytes to the STM32 (e.g. a "T,<unix ms>" clock line from a browser). */
void link_send_to_stm32(const char *data, size_t len);
link_stats_t link_stats(void);

/* Standard (zlib/IEEE) CRC-32, same as shared/charger-monitor/cm_wire.c on the STM32. */
uint32_t link_crc32(const uint8_t *p, size_t len);
