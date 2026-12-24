/* Session files on the STM32's SD card, fetched over the link (protocol v1,
 * docs/charger-monitor/link-protocol.md). The STM32 stays the only SD reader/writer. */
#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "esp_http_server.h"

void files_start(void);

/* An L1/D1/E1 line from the STM32 (called from the link task). */
void files_on_reply(const char *line, size_t len);

/* GET /api/sessions: JSON list of session files. */
esp_err_t files_list_handler(httpd_req_t *req);

/* GET /api/sessions/<name>: streams the file (in a worker task, so the web
 * server and the live feed keep running during a slow download). */
esp_err_t files_download_handler(httpd_req_t *req);
