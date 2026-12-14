#include "history.h"
#include "esp_heap_caps.h"
#include "esp_random.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <stdlib.h>
#include <string.h>

#define CAPACITY 86400u
#define DETAIL_CAPACITY 7200u
static detail_t *details;
uint32_t detail_capacity(void) { return details ? DETAIL_CAPACITY : 0; }
#define PAGE_RECORDS 4096u
static history_sample_t *ring;
static history_sample_t latest; /* link task owns this copy */
static bool seen;
static uint32_t last_ms, generation, head, tail;
static SemaphoreHandle_t lock;
static QueueHandle_t requests;

uint32_t history_capacity(void) { return ring ? CAPACITY : 0; }

void history_reset(void)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    do { generation = esp_random(); } while (!generation || generation == UINT32_MAX || generation == latest.generation);
    head = tail = 0;
    seen = false;
    xSemaphoreGive(lock);
}

static uint32_t lower_bound(uint32_t second);

static const history_sample_t *record(history_sample_t sample, const detail_t *detail)
{
    if (seen && sample.uptime_ms < last_ms) history_reset();
    last_ms = sample.uptime_ms;
    const uint32_t second = last_ms / 1000;
    if (seen && latest.uptime_ms / 1000 == second) return &latest;
    sample.generation = generation;
    sample.sequence = seen ? latest.sequence + 1 : 1;
    seen = true;
    latest = sample;
    if (ring) {
        xSemaphoreTake(lock, portMAX_DELAY);
        if (head - tail == CAPACITY) tail++;
        if (details) details[head % DETAIL_CAPACITY] = *detail;
        ring[head++ % CAPACITY] = sample;
        /* Large link outages can expire many rows at once. */
        if (second >= CAPACITY) tail = lower_bound(second - CAPACITY + 1);
        xSemaphoreGive(lock);
    }
    return &latest;
}

const history_sample_t *history_snapshot(const char *json)
{
    history_sample_t sample;
    detail_t detail;
    if (!history_decode(json, &sample, &detail)) return NULL;
    return record(sample, &detail);
}

/* First absolute ring index whose uptime second is at least "second".
 * Call with the lock held. head/tail restart when the 32-bit STM32 clock wraps. */
static uint32_t lower_bound(uint32_t second)
{
    uint32_t lo = tail, hi = head;
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo) / 2;
        if (ring[mid % CAPACITY].uptime_ms / 1000 < second) lo = mid + 1;
        else hi = mid;
    }
    return lo;
}

static bool parameter(const char *query, const char *name, uint32_t fallback, uint32_t *value)
{
    char text[16];
    esp_err_t err = httpd_query_key_value(query, name, text, sizeof text);
    if (err == ESP_ERR_NOT_FOUND) { *value = fallback; return true; }
    if (err != ESP_OK || text[0] < '0' || text[0] > '9') return false;
    char *end;
    unsigned long long n = strtoull(text, &end, 10);
    if (*end || n >= UINT32_MAX) return false;
    *value = n;
    return true;
}

/* One fitted channel only. Read in short batches and never hold the ring
 * mutex across socket writes. Missing samples retain their uptime. */
static void serve_channel(httpd_req_t *req, uint32_t channel, uint32_t since, uint32_t expected)
{
    if (!details) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        httpd_resp_sendstr(req, "No detail storage");
        return;
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    const uint32_t gen = generation, end = head;
    uint32_t i = since == UINT32_MAX ? tail : lower_bound(since + 1);
    if (end - i > DETAIL_CAPACITY) i = end - DETAIL_CAPACITY;
    const uint32_t newest = end > tail ? ring[(end - 1) % CAPACITY].uptime_ms / 1000 : 0;
    if (newest >= DETAIL_CAPACITY) {
        uint32_t first = lower_bound(newest - DETAIL_CAPACITY + 1);
        if (i < first) i = first;
    }
    const uint32_t header[] = { 0x31444d43, gen, channel, end - i };
    xSemaphoreGive(lock);
    if (expected && gen != expected) {
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_sendstr(req, "Monitor restarted");
        return;
    }
    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    if (httpd_resp_send_chunk(req, (const char *)header, sizeof header) != ESP_OK) return;
    const unsigned c = channel % CHANNELS;
    static struct { uint32_t ms; int32_t value; uint8_t balance, replay; uint16_t session; } rows[128];
    _Static_assert(sizeof rows[0] == 12, "CMD1 layout");
    while (i < end) {
        const uint32_t count = end - i < 128 ? end - i : 128;
        xSemaphoreTake(lock, portMAX_DELAY);
        bool valid = generation == gen && i >= tail && head - i <= DETAIL_CAPACITY;
        for (unsigned k = 0; valid && k < count; ++k) {
            const detail_t *d = &details[(i+k) % DETAIL_CAPACITY];
            const history_sample_t *r = &ring[(i+k) % CAPACITY];
            const uint16_t mask = r->balance[c / CM_PACK_CELLS];
            rows[k].ms = r->uptime_ms;
            rows[k].value = channel < CHANNELS ? (int32_t)d->mv[c] : d->temp[c];
            rows[k].balance = mask == UINT16_MAX ? 2 : (mask >> (c % CM_PACK_CELLS)) & 1;
            rows[k].replay = r->replay;
            rows[k].session = r->recording == 3 ? r->session : 0;
        }
        xSemaphoreGive(lock);
        if (!valid || httpd_resp_send_chunk(req, (const char *)rows, sizeof rows[0]*count) != ESP_OK) {
            httpd_sess_trigger_close(req->handle, httpd_req_to_sockfd(req));
            return;
        }
        i += count;
    }
    httpd_resp_send_chunk(req, NULL, 0);
}

static void serve_page(httpd_req_t *req)
{
    char query[128] = "";
    uint32_t since, through, window, expected, channel;
    if ((httpd_req_get_url_query_len(req) && httpd_req_get_url_query_str(req, query, sizeof query) != ESP_OK) ||
        !parameter(query, "channel", UINT32_MAX, &channel) ||
        (channel != UINT32_MAX && channel >= 2 * CHANNELS) ||
        !parameter(query, "since", UINT32_MAX, &since) || !parameter(query, "through", UINT32_MAX, &through) ||
        !parameter(query, "window", CAPACITY, &window) || !parameter(query, "g", 0, &expected)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid history query");
        return;
    }
    if (channel != UINT32_MAX) {
        serve_channel(req, channel, since, expected);
        return;
    }
    /* No socket I/O under the producer lock. Pin the upper time across pages. */
    xSemaphoreTake(lock, portMAX_DELAY);
    const uint32_t gen = generation;
    const uint32_t newest = head > tail ? ring[(head - 1) % CAPACITY].uptime_ms / 1000 : 0;
    if (through > newest) through = newest;
    uint32_t start = window && through >= window ? through - window + 1 : 0;
    if (since != UINT32_MAX && since >= start) start = since + 1;
    uint32_t i = lower_bound(start);
    uint32_t end = lower_bound(through + 1);
    if (i > end) i = end;
    const uint32_t remaining = end - i;
    if (remaining > PAGE_RECORDS) end = i + PAGE_RECORDS;
    const uint32_t next = end > i ? ring[(end - 1) % CAPACITY].uptime_ms / 1000 : through;
    const uint32_t header[] = { 0x31484d43, gen, through, next, end-i, remaining > PAGE_RECORDS, 64, 0 };
    xSemaphoreGive(lock);
    if (expected && gen != expected) {
        httpd_resp_set_status(req, "409 Conflict");
        httpd_resp_sendstr(req, "Monitor restarted");
        return;
    }
    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    if (httpd_resp_send_chunk(req, (const char *)header, sizeof header) != ESP_OK) return;
    static history_sample_t chunk[64]; /* single worker */
    while (i < end) {
        uint32_t count = end - i;
        if (count > 64) count = 64;
        xSemaphoreTake(lock, portMAX_DELAY);
        bool valid = generation == gen && i >= tail;
        if (valid) {
            for (uint32_t k = 0; k < count; k++) chunk[k] = ring[(i + k) % CAPACITY];
        }
        xSemaphoreGive(lock);
        if (!valid) {
            httpd_sess_trigger_close(req->handle, httpd_req_to_sockfd(req));
            return;
        }
        if (httpd_resp_send_chunk(req, (const char *)chunk, count * sizeof *chunk) != ESP_OK) return;
        i += count;
    }
    httpd_resp_send_chunk(req, NULL, 0);
}

static void worker(void *arg)
{
    httpd_req_t *req;
    while (xQueueReceive(requests, &req, portMAX_DELAY)) {
        serve_page(req);
        httpd_req_async_handler_complete(req);
    }
    vTaskDelete(NULL);
}

esp_err_t history_handler(httpd_req_t *req)
{
    if (!ring) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        return httpd_resp_sendstr(req, "Rolling history unavailable");
    }
    httpd_req_t *copy;
    if (httpd_req_async_handler_begin(req, &copy) != ESP_OK)
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "History request busy");
    if (!xQueueSend(requests, &copy, 0)) {
        httpd_resp_set_status(copy, "429 Too Many Requests");
        httpd_resp_sendstr(copy, "History worker busy");
        httpd_req_async_handler_complete(copy);
    }
    return ESP_OK;
}

void history_start(void)
{
    lock = xSemaphoreCreateMutex();
    configASSERT(lock);
    history_reset();
    ring = heap_caps_malloc(CAPACITY * sizeof(*ring), MALLOC_CAP_SPIRAM);
    if (ring) {
        requests = xQueueCreate(3, sizeof(httpd_req_t *));
        if (!requests || xTaskCreate(worker, "history", 4096, NULL, 4, NULL) != pdPASS) {
            heap_caps_free(ring);
            ring = NULL;
        }
    }
    if (ring) details = heap_caps_malloc(DETAIL_CAPACITY * sizeof(*details), MALLOC_CAP_SPIRAM);
    ESP_LOGW("history", "%u records, %u detail records, %u PSRAM bytes free", history_capacity(), detail_capacity(),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
}
