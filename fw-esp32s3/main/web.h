#pragma once

#include <stddef.h>
#include "history.h"

void web_start(void);

/* Latest STM32 snapshot (JSON, CRC already checked): pushed to every WebSocket client. */
void web_publish_snapshot(const char *json, size_t len, const history_sample_t *sample);
