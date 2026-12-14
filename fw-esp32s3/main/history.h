#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_http_server.h"

/* CMH1 little-endian wire layout. Values are meaningful only at quality 2.
 * Quality is stored separately for voltage, current, cell and balancer temperatures. */
typedef struct {
    uint32_t generation, uptime_ms;
    int32_t positive_ma, negative_ma;
    uint16_t low_mv, high_mv;
    int8_t cool_cell, hot_cell, hot_balancer;
    uint8_t voltage_q, current_q, cell_q, balancer_q;
    uint8_t cells_seen, balancers_seen, replay;
    uint8_t padding[2];
    uint32_t sequence;
    uint8_t reserved[28];
} history_sample_t;

_Static_assert(sizeof(history_sample_t) == 64, "CMH1 record size");
_Static_assert(offsetof(history_sample_t, voltage_q) == 23 && offsetof(history_sample_t, sequence) == 32,
               "CMH1 wire offsets");
void history_start(void);
uint32_t history_capacity(void);
void history_reset(void);
bool history_decode(const char *json, history_sample_t *sample);
const history_sample_t *history_snapshot(const char *json);
esp_err_t history_handler(httpd_req_t *req);
