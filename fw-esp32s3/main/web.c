/*
 * Web server on the hotspot:
 *   /           the web app (built into flash, see fw-esp32s3/embed_web.py)
 *   /ws         WebSocket: every valid STM32 snapshot (JSON) pushed to each client
 *   /api/info   firmware and link status
 *
 * A slow or vanished client is dropped; it never delays the link task or the
 * STM32 (the snapshot is copied and sent from the server's own task).
 */
#include "web.h"

#include <stdio.h>
#include <string.h>

#include "esp_http_server.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "files.h"
#include "link.h"
#include "web_assets.h"
#include "mbedtls/base64.h"

#define FW_VERSION "0.2.2-bugfixes"
#define SNAP_MAX   4096

static httpd_handle_t s_server;
static SemaphoreHandle_t s_lock;
static char s_snap[SNAP_MAX];
static size_t s_snap_len;
static volatile bool s_send_queued;

static void broadcast(void *arg)
{
    (void)arg;
    static char out[SNAP_MAX];
    size_t len;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    len = s_snap_len;
    memcpy(out, s_snap, len);
    s_send_queued = false;
    xSemaphoreGive(s_lock);

    int fds[CONFIG_LWIP_MAX_SOCKETS];
    size_t n = CONFIG_LWIP_MAX_SOCKETS;
    if (httpd_get_client_list(s_server, &n, fds) != ESP_OK)
        return;
    httpd_ws_frame_t frame = {
        .final = true,
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)out,
        .len = len,
    };
    for (size_t i = 0; i < n; i++) {
        if (httpd_ws_get_fd_info(s_server, fds[i]) != HTTPD_WS_CLIENT_WEBSOCKET)
            continue;
        if (httpd_ws_send_frame_async(s_server, fds[i], &frame) != ESP_OK)
            httpd_sess_trigger_close(s_server, fds[i]);
    }
}

void web_publish_snapshot(const char *json, size_t len, const history_sample_t *sample)
{
    if (!s_server || len > SNAP_MAX)
        return;
    bool queue = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    memcpy(s_snap, json, len);
    s_snap_len = len;
    /* Include the exact stored sample, even if the broadcast coalesces two J1s. */
    if (sample && len && json[len-1] == '}' && len + 100 <= sizeof s_snap) {
        char *p = s_snap + len - 1;
        memcpy(p, ",\"hist\":\"", 9);
        size_t n;
        if (mbedtls_base64_encode((unsigned char *)p + 9, 89, &n,
                                  (const unsigned char *)sample, sizeof *sample) == 0) {
            memcpy(p + 9 + n, "\"}", 2);
            s_snap_len = len - 1 + 9 + n + 2;
        }
    }
    if (!s_send_queued)
        queue = s_send_queued = true;
    xSemaphoreGive(s_lock);
    if (queue && httpd_queue_work(s_server, broadcast, NULL) != ESP_OK) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_send_queued = false;
        xSemaphoreGive(s_lock);
    }
}

static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET)
        return ESP_OK; /* handshake done; snapshots arrive via broadcast() */
    /* Echo the heartbeat locally. Only the clock line goes to the STM32. */
    uint8_t buf[48];
    httpd_ws_frame_t f = { .payload = buf };
    if (httpd_ws_recv_frame(req, &f, 0) != ESP_OK)
        return ESP_FAIL;
    if (f.len >= sizeof buf)
        return ESP_FAIL; /* unread payload would corrupt the framing: close this client */
    if (httpd_ws_recv_frame(req, &f, f.len) != ESP_OK)
        return ESP_FAIL;
    if (f.type == HTTPD_WS_TYPE_TEXT && f.len == 1 && buf[0] == 'P')
        return httpd_ws_send_frame(req, &f);
    if (f.type == HTTPD_WS_TYPE_TEXT && f.len > 2 && buf[0] == 'T' && buf[1] == ',') {
        buf[f.len] = '\n';
        link_send_to_stm32((const char *)buf, f.len + 1);
    }
    return ESP_OK;
}

static esp_err_t info_handler(httpd_req_t *req)
{
    const link_stats_t ls = link_stats();
    const int64_t age_ms = ls.last_snapshot_us ? (esp_timer_get_time() - ls.last_snapshot_us) / 1000 : -1;
    char body[512];
    snprintf(body, sizeof body,
             "{\"monitor_version\":\"%s\",\"uart_errors\":%lu,\"uart_overflows\":%lu,\"long_lines\":%lu,"
             "\"fw\":\"%s\",\"snapshots_ok\":%lu,\"snapshots_bad\":%lu,\"last_snapshot_age_ms\":%lld,"
             "\"history_capacity\":%lu,\"detail_capacity\":%lu,\"heap_free_bytes\":%u,\"uptime_ms\":%lld,\"psram_free_bytes\":%u}",
             ls.monitor_version, (unsigned long)ls.uart_errors, (unsigned long)ls.uart_overflows,
             (unsigned long)ls.long_lines, FW_VERSION,
             (unsigned long)ls.snapshots_ok, (unsigned long)ls.snapshots_bad, (long long)age_ms,
             (unsigned long)history_capacity(), (unsigned long)detail_capacity(),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (long long)(esp_timer_get_time()/1000),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, body);
}

static const web_asset_t *find_asset(const char *path)
{
    for (unsigned i = 0; i < web_asset_count; i++)
        if (strcmp(web_assets[i].path, path) == 0)
            return &web_assets[i];
    return NULL;
}

static esp_err_t static_handler(httpd_req_t *req)
{
    char path[128];
    size_t n = strcspn(req->uri, "?#");
    if (n >= sizeof path)
        n = sizeof path - 1;
    memcpy(path, req->uri, n);
    path[n] = '\0';

    const web_asset_t *a = strcmp(path, "/") == 0 ? find_asset("/index.html") : find_asset(path);
    if (!a && !strchr(path, '.'))
        a = find_asset("/index.html"); /* app routes */
    if (!a)
        return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Not found");

    httpd_resp_set_type(req, a->mime);
    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    /* Vite names assets by content hash, so they can be cached for good. */
    httpd_resp_set_hdr(req, "Cache-Control",
                       strncmp(a->path, "/assets/", 8) == 0 ? "public, max-age=31536000, immutable" : "no-cache");
    return httpd_resp_send(req, (const char *)a->gz, (ssize_t)a->len);
}

void web_start(void)
{
    s_lock = xSemaphoreCreateMutex();

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.uri_match_fn = httpd_uri_match_wildcard;
    cfg.lru_purge_enable = true;
    cfg.max_open_sockets = 12; /* 4 hotspot clients, each with a WebSocket, page loads and a download */
    cfg.send_wait_timeout = 2;
    cfg.recv_wait_timeout = 5;
    ESP_ERROR_CHECK(httpd_start(&s_server, &cfg));

    static const httpd_uri_t ws = { .uri = "/ws", .method = HTTP_GET, .handler = ws_handler, .is_websocket = true };
    static const httpd_uri_t info = { .uri = "/api/info", .method = HTTP_GET, .handler = info_handler };
    static const httpd_uri_t history = { .uri = "/api/history", .method = HTTP_GET, .handler = history_handler };
    static const httpd_uri_t list = { .uri = "/api/sessions", .method = HTTP_GET, .handler = files_list_handler };
    static const httpd_uri_t dl = { .uri = "/api/sessions/*", .method = HTTP_GET, .handler = files_download_handler };
    static const httpd_uri_t files = { .uri = "/*", .method = HTTP_GET, .handler = static_handler };
    httpd_register_uri_handler(s_server, &ws);
    httpd_register_uri_handler(s_server, &info);
    httpd_register_uri_handler(s_server, &history);
    httpd_register_uri_handler(s_server, &list);
    httpd_register_uri_handler(s_server, &dl);
    httpd_register_uri_handler(s_server, &files);
}
