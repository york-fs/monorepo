#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "esp_http_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "history_sample.h"

void web_start(void);

/* Latest STM32 snapshot (JSON, CRC already checked): pushed to every WebSocket client. */
void web_publish_snapshot(const char *json, size_t len, const history_sample_t *sample);

/* From a URI handler: queue a slow request (httpd_req_t *) for a worker task,
 * or answer 503 if its queue is full. The worker ends it with web_finish();
 * ok = false drops the connection. */
esp_err_t web_defer(httpd_req_t *req, QueueHandle_t worker);
void web_finish(httpd_req_t *req, bool ok);
