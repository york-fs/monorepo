/*
 * STM32 link on UART0 (GPIO44 RX / GPIO43 TX, 921600 8N1).
 *
 * STM32 -> ESP32: everything is forwarded to the USB serial port (development
 * view), and "J1,<crc>,<json>" snapshot lines with a valid CRC are handed to
 * the web server. Damaged lines are counted and dropped.
 * PC (USB) -> STM32: forwarded unchanged (replay and bench key lines).
 *
 * Nothing here can block the STM32: the ESP32 never asserts flow control.
 */
#include "link.h"

#include <string.h>

#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "files.h"
#include "cm_file_protocol.h"
#include "history.h"
#include "web.h"

#define LINK_UART   UART_NUM_0
#define LINK_TX_PIN 43
#define LINK_RX_PIN 44
#define LINK_BAUD   921600
#define LINK_LINE_MAX    CM_FILE_REPLY_SIZE /* also fits J1 snapshots */

static link_stats_t s_stats;

static portMUX_TYPE stats_lock = portMUX_INITIALIZER_UNLOCKED;
static QueueHandle_t uart_events;

link_stats_t link_stats(void)
{
    portENTER_CRITICAL(&stats_lock);
    link_stats_t stats = s_stats;
    portEXIT_CRITICAL(&stats_lock);
    return stats;
}

static void count(uint32_t *counter)
{
    portENTER_CRITICAL(&stats_lock);
    (*counter)++;
    portEXIT_CRITICAL(&stats_lock);
}

static void uart_stats_task(void *arg)
{
    uart_event_t event;
    for (;;) {
        if (!xQueueReceive(uart_events, &event, portMAX_DELAY)) continue;
        if (event.type == UART_FRAME_ERR || event.type == UART_PARITY_ERR) count(&s_stats.uart_errors);
        if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL) count(&s_stats.uart_overflows);
    }
}

/* Standard (zlib/IEEE) CRC-32, same as shared/charger-monitor/cm_wire.c on the STM32. */
uint32_t link_crc32(const uint8_t *p, size_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    while (len--) {
        crc ^= *p++;
        for (int k = 0; k < 8; k++)
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

static int hexval(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    return -1;
}

static void handle_line(char *line, size_t len)
{
    /* Also catches a reboot whose first received uptime exceeds the old one. */
    if (strncmp(line, "# charger monitor ", 18) == 0) {
        history_reset();
        const char *v = line + 18;
        size_t n = strspn(v, "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz._-+");
        if (n && n < sizeof s_stats.monitor_version && v[n] == ' ') {
            portENTER_CRITICAL(&stats_lock);
            memcpy(s_stats.monitor_version, v, n);
            s_stats.monitor_version[n] = 0;
            portEXIT_CRITICAL(&stats_lock);
        }
    }
    /* File replies (listing, chunks, errors) go to whoever asked (files.c). */
    if (len > 3 && (memcmp(line, "L1,", 3) == 0 || memcmp(line, "D1,", 3) == 0 || memcmp(line, "E1,", 3) == 0)) {
        files_on_reply(line, len);
        return;
    }
    if (len < 13 || memcmp(line, "J1,", 3) != 0 || line[11] != ',')
        return;
    uint32_t want = 0;
    for (int i = 3; i < 11; i++) {
        const int v = hexval(line[i]);
        if (v < 0) {
            count(&s_stats.snapshots_bad);
            return;
        }
        want = (want << 4) | (uint32_t)v;
    }
    const char *json = line + 12;
    const size_t json_len = len - 12;
    if (link_crc32((const uint8_t *)json, json_len) != want) {
        count(&s_stats.snapshots_bad);
        return;
    }
    portENTER_CRITICAL(&stats_lock);
    s_stats.snapshots_ok++;
    s_stats.last_snapshot_us = esp_timer_get_time();
    portEXIT_CRITICAL(&stats_lock);
    web_publish_snapshot(json, json_len, history_snapshot(json));
}

static void stm32_to_pc_task(void *arg)
{
    (void)arg;
    static uint8_t buf[1024];
    static char line[LINK_LINE_MAX + 1]; /* room for NUL even at the wire limit */
    size_t len = 0;
    bool overlong = false;
    for (;;) {
        /* Sleep until data arrives, then drain what is already buffered. Waiting
         * to fill 1024 bytes adds a timeout to the last bytes of every reply. */
        if (uart_read_bytes(LINK_UART, buf, 1, portMAX_DELAY) != 1)
            continue;
        const int extra = uart_read_bytes(LINK_UART, buf + 1, sizeof buf - 1, 0);
        const int n = 1 + (extra > 0 ? extra : 0);
        usb_serial_jtag_write_bytes(buf, (size_t)n, 0); /* dropped if no PC is reading */
        for (int i = 0; i < n; i++) {
            const char c = (char)buf[i];
            if (c == '\n') {
                if (!overlong) {
                    if (len && line[len - 1] == '\r')
                        len--;
                    line[len] = '\0';
                    handle_line(line, len);
                }
                len = 0;
                overlong = false;
            } else if (len < LINK_LINE_MAX) {
                line[len++] = c;
            } else {
                if (!overlong) count(&s_stats.long_lines);
                overlong = true;
            }
        }
    }
}

static void pc_to_stm32_task(void *arg)
{
    (void)arg;
    static uint8_t buf[1024];
    for (;;) {
        const int n = usb_serial_jtag_read_bytes(buf, sizeof buf, portMAX_DELAY);
        if (n > 0)
            uart_write_bytes(LINK_UART, buf, (size_t)n);
    }
}

void link_send_to_stm32(const char *data, size_t len)
{
    uart_write_bytes(LINK_UART, data, len); /* driver serialises concurrent writers */
}

void link_start(void)
{
    const uart_config_t cfg = {
        .baud_rate = LINK_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(LINK_UART, 16384, 0, 32, &uart_events, 0));
    ESP_ERROR_CHECK(uart_param_config(LINK_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(LINK_UART, LINK_TX_PIN, LINK_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    usb_serial_jtag_driver_config_t usb = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    usb.tx_buffer_size = 16384;
    usb.rx_buffer_size = 16384;
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));

    ESP_ERROR_CHECK(xTaskCreate(uart_stats_task, "uart-stats", 2048, NULL, 11, NULL) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    xTaskCreate(stm32_to_pc_task, "stm2pc", 6144, NULL, 12, NULL);
    xTaskCreate(pc_to_stm32_task, "pc2stm", 4096, NULL, 10, NULL);
}
