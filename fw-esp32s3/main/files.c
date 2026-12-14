#include "files.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/message_buffer.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "link.h"
#include "cm_file_protocol.h"
#include "mbedtls/base64.h"

#define REPLY_WAIT  pdMS_TO_TICKS(1000)
#define TRIES       3
static MessageBufferHandle_t s_replies; /* variable-length LIST and READ replies */
static char response[CM_FILE_REPLY_SIZE]; /* only used while holding s_txn */
static SemaphoreHandle_t s_txn;   /* one request/reply exchange with the STM32 at a time */
static QueueHandle_t s_lists;
static QueueHandle_t s_downloads; /* async requests for the worker */

void files_on_reply(const char *line, size_t len)
{
    if (!s_replies || len >= sizeof response)
        return;
    xMessageBufferSend(s_replies, line, len + 1, pdMS_TO_TICKS(50)); /* includes NUL */
}

static void request(const char *line)
{
    while (xMessageBufferReceive(s_replies, response, sizeof response, 0)) {
        /* Discard late replies to an earlier request. */
    }
    /* Leading newline: the first byte of a burst can arrive damaged at the
     * STM32, which then drops that line; this way it only spoils an empty one. */
    link_send_to_stm32("\n", 1);
    link_send_to_stm32(line, strlen(line));
}

static bool valid_name(const char *n)
{
    if (strlen(n) != 9 || n[0] != 'S' || n[5] != '.')
        return false;
    for (int i = 1; i < 5; i++)
        if (n[i] < '0' || n[i] > '9')
            return false;
    return strcmp(n + 6, "CSV") == 0 || strcmp(n + 6, "CAN") == 0;
}

/* ---- listing ------------------------------------------------------------ */
/* Streamed as chunked JSON, one STM32 page (Q1,LIST,<start>) at a time, so
 * any number of sessions fits and a download can take its turn between pages.
 * A page with a missing line is asked for again. An STM32 too old for pages
 * answers BADREQ, and then gets the original one-burst Q1,LIST. */
#define PAGE_JSON 4096 /* 32 entries of at most ~90 bytes */

typedef enum { PAGE_MORE, PAGE_END, PAGE_RETRY, PAGE_NOCARD, PAGE_ERROR, PAGE_OLD_STM32 } page_result_t;

/* One page into json (entries only, each preceded by a comma when *first is
 * false). On PAGE_MORE / PAGE_END, *next is the index to ask for next. */
static page_result_t list_page(unsigned long start, bool legacy, char *json, size_t size, size_t *n, bool first,
                               unsigned long *next)
{
    char q[32];
    if (legacy)
        snprintf(q, sizeof q, "Q1,LIST\n");
    else
        snprintf(q, sizeof q, "Q1,LIST,%lu\n", start);
    request(q);
    unsigned long got = 0;
    *n = 0;
    json[0] = '\0';
    while (xMessageBufferReceive(s_replies, response, sizeof response, REPLY_WAIT)) {
        if (strncmp(response, "E1,", 3) == 0) {
            if (strncmp(response, "E1,NOCARD", 9) == 0)
                return PAGE_NOCARD;
            return !legacy && start == 0 && strncmp(response, "E1,BADREQ", 9) == 0 ? PAGE_OLD_STM32 : PAGE_ERROR;
        }
        unsigned long v;
        if (sscanf(response, "L1,MORE,%lu", &v) == 1) {
            *next = v;
            return v == start + got && v > start ? PAGE_MORE : PAGE_RETRY;
        }
        if (sscanf(response, "L1,END,%lu", &v) == 1) {
            *next = v;
            /* Paged: END carries the total entry count, so check this page.
             * Legacy: END carries the number sent, nothing to compare. */
            return legacy || v == start + got ? PAGE_END : PAGE_RETRY;
        }
        char name[16], date[20];
        unsigned long fsize;
        int open;
        if (sscanf(response, "L1,%12[^,],%lu,%19[^,],%d", name, &fsize, date, &open) != 4)
            continue;
        got++;
        if (*n + 128 >= size) {
            if (legacy)
                continue; /* no paging: nothing better to do than drop the rest */
            return PAGE_RETRY;
        }
        *n += (size_t)snprintf(json + *n, size - *n, "%s{\"name\":\"%s\",\"size\":%lu,\"date\":\"%s\",\"open\":%s}",
                               first && got == 1 ? "" : ",", name, fsize, date, open ? "true" : "false");
    }
    return PAGE_RETRY; /* timeout */
}

static esp_err_t send_list(httpd_req_t *req)
{
    static char json[PAGE_JSON]; /* single list worker */
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    const char *err = NULL;
    bool legacy = false, first = true, done = false;
    unsigned long start = 0;
    esp_err_t sent = httpd_resp_sendstr_chunk(req, "{\"files\":[");
    while (sent == ESP_OK && !done && !err) {
        /* Hold the link only for one page: a download fetches its chunks in between. */
        if (xSemaphoreTake(s_txn, pdMS_TO_TICKS(3000)) != pdTRUE) {
            err = "busy";
            break;
        }
        page_result_t r = PAGE_RETRY;
        size_t n = 0;
        unsigned long next = 0;
        for (int t = 0; t < TRIES && r == PAGE_RETRY; t++) {
            r = list_page(start, legacy, json, sizeof json, &n, first, &next);
            if (r == PAGE_OLD_STM32) {
                legacy = true;
                r = PAGE_RETRY;
                t--; /* the switch itself isn't a failed try */
            }
        }
        xSemaphoreGive(s_txn);
        switch (r) {
        case PAGE_MORE:
        case PAGE_END:
            if (n) {
                sent = httpd_resp_send_chunk(req, json, (ssize_t)n);
                first = false;
            }
            start = next;
            done = r == PAGE_END;
            break;
        case PAGE_NOCARD: err = "nocard"; break;
        case PAGE_ERROR: err = "error"; break;
        default: err = "timeout"; break;
        }
    }
    if (sent != ESP_OK)
        return ESP_FAIL; /* client went away */
    char tail[48];
    if (err)
        snprintf(tail, sizeof tail, "],\"error\":\"%s\"}", err);
    else
        snprintf(tail, sizeof tail, "]}");
    httpd_resp_sendstr_chunk(req, tail);
    return httpd_resp_sendstr_chunk(req, NULL);
}

/* Slow SD operations must not hold up WebSocket broadcasts. */
static void list_worker(void *arg)
{
    httpd_req_t *req;
    for (;;) {
        if (!xQueueReceive(s_lists, &req, portMAX_DELAY)) continue;
        if (send_list(req) != ESP_OK)
            httpd_sess_trigger_close(req->handle, httpd_req_to_sockfd(req));
        httpd_req_async_handler_complete(req);
    }
}

esp_err_t files_list_handler(httpd_req_t *req)
{
    httpd_req_t *copy;
    if (httpd_req_async_handler_begin(req, &copy) != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "busy");
    if (!xQueueSend(s_lists, &copy, 0)) {
        httpd_resp_send_err(copy, HTTPD_500_INTERNAL_SERVER_ERROR, "busy");
        httpd_req_async_handler_complete(copy);
    }
    return ESP_OK;
}

static int read_reply(const char *name, unsigned long offset, uint8_t *out, bool *busy)
{
    if (!xMessageBufferReceive(s_replies, response, sizeof response, REPLY_WAIT)) return -1;
    if (strncmp(response, "E1,BUSY", 7) == 0) *busy = true;
    char rname[16];
    unsigned long roff, len, crc;
    int pos = 0;
    if (sscanf(response, "D1,%12[^,],%lu,%lu,%8lx,%n", rname, &roff, &len, &crc, &pos) != 4 || !pos ||
        strcmp(rname, name) != 0 || roff != offset || len > CM_FILE_MAX_BYTES)
        return -1;
    size_t got = 0;
    const char *b64 = response + pos;
    if (mbedtls_base64_decode(out, CM_FILE_MAX_BYTES, &got, (const unsigned char *)b64, strlen(b64)) != 0 ||
        got != len || link_crc32(out, got) != crc) return -1;
    return (int)got;
}

/* After a full-size first block, queue two reads together. The U5 can read
 * the second while the first drains over UART. Two replies fit the 16 KiB
 * TX ring with space for telemetry. Drain both even on a short read/error.
 * Retry one block at a time on an older peer or a damaged exchange. */
static int fetch_chunk_locked(const char *name, unsigned long offset, uint8_t *out, bool *busy, bool *pair)
{
    char q[96];
    int n = -1;
    xSemaphoreTake(s_txn, portMAX_DELAY);
    for (int t = 0; t < TRIES && !*busy; ++t) {
        int used = snprintf(q, sizeof q, "Q1,READ,%s,%lu,%u\n", name, offset, CM_FILE_MAX_BYTES);
        if (*pair)
            snprintf(q + used, sizeof q - used, "Q1,READ,%s,%lu,%u\n", name, offset + CM_FILE_MAX_BYTES, CM_FILE_MAX_BYTES);
        request(q);
        n = read_reply(name, offset, out, busy);
        if (*pair) {
            int next = read_reply(name, offset + CM_FILE_MAX_BYTES, out + CM_FILE_MAX_BYTES, busy);
            if (n == CM_FILE_MAX_BYTES && next >= 0) {
                n += next;
                *pair = next == CM_FILE_MAX_BYTES;
            } else *pair = false;
        } else if (offset == 0 && n == CM_FILE_MAX_BYTES) *pair = true;
        if (n >= 0) break;
    }
    xSemaphoreGive(s_txn);
    return *busy ? -1 : n;
}

static void download_worker(void *arg)
{
    (void)arg;
    static uint8_t chunk[2 * CM_FILE_MAX_BYTES];
    httpd_req_t *req;
    for (;;) {
        if (xQueueReceive(s_downloads, &req, portMAX_DELAY) != pdTRUE)
            continue;
        const char *name = strrchr(req->uri, '/') + 1;
        bool busy = false, ok = true, pair = false;
        unsigned long offset = 0;
        int n = fetch_chunk_locked(name, 0, chunk, &busy, &pair);
        if (n < 0) {
            httpd_resp_send_err(req, busy ? HTTPD_400_BAD_REQUEST : HTTPD_404_NOT_FOUND,
                                busy ? "Session still recording: download it once it closes" : "Could not read file");
        } else {
            char disp[64];
            snprintf(disp, sizeof disp, "attachment; filename=\"%s\"", name);
            httpd_resp_set_type(req, strstr(name, ".CSV") ? "text/csv" : "text/plain");
            httpd_resp_set_hdr(req, "Content-Disposition", disp);
            while (n > 0) {
                if (httpd_resp_send_chunk(req, (const char *)chunk, n) != ESP_OK) {
                    ok = false; /* client went away */
                    break;
                }
                offset += (unsigned long)n;
                n = fetch_chunk_locked(name, offset, chunk, &busy, &pair);
            }
            if (ok && n == 0)
                httpd_resp_send_chunk(req, NULL, 0); /* complete */
            else
                httpd_sess_trigger_close(req->handle, httpd_req_to_sockfd(req));
        }
        httpd_req_async_handler_complete(req);
    }
}

esp_err_t files_download_handler(httpd_req_t *req)
{
    const char *name = strrchr(req->uri, '/');
    if (!name || !valid_name(name + 1))
        return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "No such session file");
    httpd_req_t *copy = NULL;
    if (httpd_req_async_handler_begin(req, &copy) != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "async");
    if (xQueueSend(s_downloads, &copy, 0) != pdTRUE) {
        httpd_resp_send_err(copy, HTTPD_500_INTERNAL_SERVER_ERROR, "Another download is in progress");
        httpd_req_async_handler_complete(copy);
    }
    return ESP_OK;
}

void files_start(void)
{
    s_replies = xMessageBufferCreate(2 * CM_FILE_REPLY_SIZE + 32);
    s_txn = xSemaphoreCreateMutex();
    s_lists = xQueueCreate(2, sizeof(httpd_req_t *));
    ESP_ERROR_CHECK(s_lists && xTaskCreate(list_worker, "files", 5120, NULL, 5, NULL) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    s_downloads = xQueueCreate(1, sizeof(httpd_req_t *));
    /* Lower priority than the link task: recording and live data come first. */
    xTaskCreate(download_worker, "download", 6144, NULL, 5, NULL);
}
