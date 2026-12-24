/*
 * Web server on the hotspot:
 *   /           the web app (built into flash, see fw-esp32s3/embed_web.py)
 *   /ws         WebSocket: every valid STM32 snapshot (JSON) pushed to each client
 *   /api/info   firmware and link status
 *
 * A client that falls behind misses snapshots; it never delays the others, the
 * link task or the STM32 (the server's own task sends, without blocking).
 */
#include "web.h"

#include <stdio.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>

#include "esp_http_server.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "files.h"
#include "history.h"
#include "link.h"
#include "web_assets.h"
#include "mbedtls/base64.h"

#define FW_VERSION "0.2.2-bugfixes"
#define SNAP_MAX   4096
#define SEND_TIMEOUT_S   2  /* handlers in the server task: a stuck client holds up everyone */
#define WORKER_TIMEOUT_S 10 /* workers: ride out a Wi-Fi dropout during a download */
#define SERVER_STUCK_US  (60 * 1000000LL)

static httpd_handle_t s_server;
static SemaphoreHandle_t s_lock;
static char s_snap[SNAP_MAX];
static size_t s_snap_len;
static bool s_send_queued;
static int64_t s_queued_at;

/* Writable means lwIP has over 2880 bytes free (TCP_SNDLOWAT), more than any
 * snapshot, so a frame goes out whole or not at all. */
static bool writable(int fd)
{
    fd_set set;
    FD_ZERO(&set);
    FD_SET(fd, &set);
    struct timeval now = { 0 };
    return select(fd + 1, NULL, &set, NULL, &now) == 1;
}

static void broadcast(void *arg)
{
    (void)arg;
    /* Text frame header with a 16-bit length, then the snapshot. Not
     * httpd_ws_send_frame_async(): it blocks, and takes a short write as sent. */
    static char out[4 + SNAP_MAX];
    size_t len;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    len = s_snap_len;
    memcpy(out + 4, s_snap, len);
    s_send_queued = false;
    xSemaphoreGive(s_lock);

    int fds[CONFIG_LWIP_MAX_SOCKETS];
    size_t n = CONFIG_LWIP_MAX_SOCKETS;
    if (httpd_get_client_list(s_server, &n, fds) != ESP_OK)
        return;
    out[0] = (char)0x81;
    out[1] = 126;
    out[2] = (char)(len >> 8);
    out[3] = (char)len;
    for (size_t i = 0; i < n; i++) {
        if (httpd_ws_get_fd_info(s_server, fds[i]) != HTTPD_WS_CLIENT_WEBSOCKET)
            continue;
        if (!writable(fds[i]))
            continue; /* behind: it gets a newer snapshot once it catches up */
        if (httpd_socket_send(s_server, fds[i], out, 4 + len, MSG_DONTWAIT) != (int)(4 + len))
            httpd_sess_trigger_close(s_server, fds[i]);
    }
}

void web_publish_snapshot(const char *json, size_t len, const history_sample_t *sample)
{
    if (!s_server || len < 126 || len > SNAP_MAX)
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
    const int64_t now = esp_timer_get_time();
    if (!s_send_queued) {
        queue = s_send_queued = true;
        s_queued_at = now;
    } else if (now - s_queued_at > SERVER_STUCK_US) {
        esp_restart(); /* the server task is stuck and nothing else would notice */
    }
    xSemaphoreGive(s_lock);
    if (queue && httpd_queue_work(s_server, broadcast, NULL) != ESP_OK) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_send_queued = false;
        xSemaphoreGive(s_lock);
    }
}

static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) /* not an upgrade: IDF answers those itself */
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "WebSocket only");
    /* Echo the heartbeat locally. Only the clock line goes to the STM32. */
    uint8_t buf[48] = { 0 };
    httpd_ws_frame_t f = { .payload = buf };
    if (httpd_ws_recv_frame(req, &f, 0) != ESP_OK)
        return ESP_FAIL;
    if (f.len == 0)
        return ESP_OK;
    if (f.len >= sizeof buf)
        return ESP_FAIL; /* unread payload would corrupt the framing: close this client */
    if (httpd_ws_recv_frame(req, &f, f.len) != ESP_OK)
        return ESP_FAIL;
    if (f.type == HTTPD_WS_TYPE_TEXT && f.len == 1 && buf[0] == 'P')
        return httpd_ws_send_frame(req, &f);
    /* Digits only: the STM32 also takes keys, replay frames and file requests
     * on this link, one per line. */
    const char *text = (const char *)buf;
    if (f.type == HTTPD_WS_TYPE_TEXT && f.len > 2 && strncmp(text, "T,", 2) == 0 &&
        strspn(text + 2, "0123456789") == f.len - 2) {
        char line[sizeof buf + 2];
        link_send_to_stm32(line, (size_t)snprintf(line, sizeof line, "\n%s\n", text));
    }
    return ESP_OK;
}

static void set_send_timeout(httpd_req_t *req, int seconds)
{
    const struct timeval tv = { .tv_sec = seconds };
    setsockopt(httpd_req_to_sockfd(req), SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
}

esp_err_t web_defer(httpd_req_t *req, QueueHandle_t worker)
{
    httpd_req_t *copy;
    /* Only the server task queues, so a free slot stays free. Refusing on the
     * original request matters: completing a copy here can deadlock the server. */
    if (!uxQueueSpacesAvailable(worker) || httpd_req_async_handler_begin(req, &copy) != ESP_OK) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        return httpd_resp_sendstr(req, "The monitor is busy. Try again shortly.");
    }
    set_send_timeout(copy, WORKER_TIMEOUT_S);
    xQueueSend(worker, &copy, 0);
    return ESP_OK;
}

void web_finish(httpd_req_t *req, bool ok)
{
    if (ok)
        set_send_timeout(req, SEND_TIMEOUT_S); /* the server task may reuse the connection */
    else
        httpd_sess_trigger_close(req->handle, httpd_req_to_sockfd(req)); /* never leave a cut-off reply open */
    httpd_req_async_handler_complete(req);
}

static esp_err_t info_handler(httpd_req_t *req)
{
    const link_stats_t ls = link_stats();
    const int64_t age_ms = ls.last_snapshot_us ? (esp_timer_get_time() - ls.last_snapshot_us) / 1000 : -1;
    char body[512];
    snprintf(body, sizeof body,
             "{\"uart_errors\":%lu,\"uart_overflows\":%lu,\"long_lines\":%lu,"
             "\"fw\":\"%s\",\"snapshots_ok\":%lu,\"snapshots_bad\":%lu,\"last_snapshot_age_ms\":%lld,"
             "\"history_capacity\":%lu,\"detail_capacity\":%lu,\"heap_free_bytes\":%u,\"uptime_ms\":%lld,\"psram_free_bytes\":%u}",
             (unsigned long)ls.uart_errors, (unsigned long)ls.uart_overflows,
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
    cfg.send_wait_timeout = SEND_TIMEOUT_S;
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
