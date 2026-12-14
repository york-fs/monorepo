/* Web app files built into the firmware (generated table: web_assets.c). */
#pragma once

#include <stddef.h>

typedef struct {
    const char *path; /* URL path, e.g. "/index.html" */
    const char *mime;
    const unsigned char *gz; /* gzip-compressed content */
    size_t len;
} web_asset_t;

extern const web_asset_t web_assets[];
extern const unsigned web_asset_count;
