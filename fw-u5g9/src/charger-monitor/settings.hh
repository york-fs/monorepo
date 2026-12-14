/* Persistent settings in the last page of internal flash (survive resets,
 * power loss and SD card formats). */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool raw_can_capture; /* companion .CAN file per session; default off (Finn, 17/11/2026) */
} settings_t;

void settings_load(void);
const settings_t *settings_get(void);

/* Writes to flash (erase + program, a few ms). Returns false on a flash error. */
bool settings_set_raw_can(bool on);
