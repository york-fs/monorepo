/* Passive FDCAN receive: bus-monitoring mode, interrupt into a bounded queue. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "cm_model.h"

typedef struct {
    uint32_t received;    /* frames read out of the FDCAN RX FIFO */
    uint32_t queue_drops; /* frames lost because the software queue was full */
    uint32_t fifo_lost;   /* RX FIFO overrun events reported by the FDCAN */
    uint32_t bitrate;     /* configured nominal bitrate, bit/s */
    bool running;         /* started and listen-only, read back from the peripheral */
} can_rx_stats_t;

/* Configure filters and interrupts, then (re)start FDCAN1. Returns false on error. */
bool can_rx_start(void);

/* Pop one frame from the queue. Returns false when empty. */
bool can_rx_pop(cm_frame_t *out);

void can_rx_stats(can_rx_stats_t *out);

/* Bus error state from the FDCAN: receive error count, the latest error code, passive/off. */
void can_rx_bus_state(uint32_t *rec, uint32_t *lec, bool *error_passive, bool *bus_off);
