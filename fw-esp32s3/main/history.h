#pragma once
#include "esp_http_server.h"
#include "history_sample.h"

void history_start(void);
uint32_t history_capacity(void);
void history_reset(void);
uint32_t detail_capacity(void);
const history_sample_t *history_snapshot(const char *json);
esp_err_t history_handler(httpd_req_t *req);
