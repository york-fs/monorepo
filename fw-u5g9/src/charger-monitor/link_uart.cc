/*
 * Non-blocking text output on USART1 (to the ESP32), used by printf.
 *
 * printf is line-buffered (_isatty returns 1), so _write normally receives
 * whole lines. A line that doesn't fit in the queue is dropped whole and
 * counted, so the main loop never waits on the UART.
 */
#include "link_uart.hh"

#include <cstddef>
#include <cstdint>

#include "hal/barrier.hh"
#include "hal/uart_status.hh"

namespace {
constexpr uint32_t k_tx_len = 16384u;
constexpr uint32_t k_rx_len = 4096u;
// Stored in the ring in place of a damaged or lost byte; it makes
// link_rx_line() discard the line it falls in.
constexpr uint8_t k_rx_damaged = 0x00u;

uint8_t s_tx[k_tx_len];
volatile uint32_t s_w; // main loop only
volatile uint32_t s_r; // advanced in the TX-complete ISR

uint8_t s_rx[k_rx_len];
volatile uint32_t s_rx_w; // ISR
volatile uint32_t s_rx_r; // main loop
bool s_rx_lost;           // ISR: bytes were dropped because the ring was full

uint32_t used() {
    return (s_w + k_tx_len - s_r) % k_tx_len;
}

bool send(const char *ptr, uint32_t len, uint32_t reserve) {
    if (len == 0u)
        return true;
    const uint32_t space = k_tx_len - 1u - used();
    if (len > space || reserve > space - len) {
        g_link_tx_dropped_lines = g_link_tx_dropped_lines + 1;
        return false;
    }
    uint32_t w = s_w;
    for (uint32_t i = 0; i < len; i++) {
        s_tx[w] = static_cast<uint8_t>(ptr[i]);
        w = (w + 1u) % k_tx_len;
    }
    hal_dmb(); // bytes in the ring before the index publishes them
    s_w = w;
    board_link_tx_interrupt(true);
    return true;
}

void rx_push(uint32_t *w, uint8_t b) {
    const uint32_t space = (s_rx_r + k_rx_len - *w - 1u) % k_rx_len;
    if (space < (s_rx_lost ? 2u : 1u)) {
        g_link_rx_overflows = g_link_rx_overflows + 1;
        s_rx_lost = true;
        return;
    }
    if (s_rx_lost) { // the line with the gap must not read as a whole one
        s_rx[*w] = k_rx_damaged;
        *w = (*w + 1u) % k_rx_len;
        s_rx_lost = false;
    }
    s_rx[*w] = b;
    *w = (*w + 1u) % k_rx_len;
}
} // namespace

volatile uint32_t g_link_tx_dropped_lines;
volatile uint32_t g_link_rx_overflows;
volatile uint32_t g_link_rx_errors;        // framing/noise/parity/overrun; expected during the ESP32 boot log
volatile uint32_t g_link_rx_dropped_lines; // lines discarded: damaged, lost bytes or too long

bool link_send(const char *ptr, uint32_t len) {
    return send(ptr, len, 0u);
}

bool link_send_diag(const char *ptr, uint32_t len) {
    return send(ptr, len, LINK_TX_RESERVED);
}

extern "C" int _write(int file, char *ptr, int len) {
    static_cast<void>(file);
    if (len > 0)
        link_send_diag(ptr, static_cast<uint32_t>(len));
    return len;
}

void link_rx_start() {
    board_link_start();
}

void link_uart_irq() {
    uint32_t w = s_rx_w;
    int c;
    while ((c = board_link_receive()) != UART_RX_EMPTY) {
        if (c < 0) {
            // Overrun (bytes lost here) or a framing, noise or parity error.
            g_link_rx_errors = g_link_rx_errors + 1;
            rx_push(&w, k_rx_damaged);
        } else {
            rx_push(&w, static_cast<uint8_t>(c));
        }
    }
    hal_dmb(); // bytes in the ring before the index publishes them
    s_rx_w = w;
    uint32_t r = s_r;
    hal_dmb();
    while (r != s_w && board_link_transmit(s_tx[r]))
        r = (r + 1u) % k_tx_len;
    hal_dmb();
    s_r = r;
    if (r == s_w)
        board_link_tx_interrupt(false);
}

/* Return the next complete line (without CR/LF, NUL-terminated), or nullptr if no
 * complete line is waiting. The line is assembled in a static buffer here, so a
 * line split across calls survives; the pointer is valid until the next call.
 * Over-long lines and lines with a damaged or lost byte are discarded. */
const char *link_rx_line() {
    static char line[LINK_LINE_MAX];
    static uint32_t len;
    static bool bad;
    while (s_rx_r != s_rx_w) {
        hal_dmb(); // read the byte only after seeing s_rx_w
        const char c = static_cast<char>(s_rx[s_rx_r]);
        hal_dmb(); // finish the read before the slot is handed back
        s_rx_r = (s_rx_r + 1u) % k_rx_len;
        if (c == '\n' || c == '\r') {
            const bool ok = !bad && len > 0u;
            line[ok ? len : 0] = '\0';
            if (bad)
                g_link_rx_dropped_lines = g_link_rx_dropped_lines + 1;
            len = 0u;
            bad = false;
            if (ok)
                return line;
            continue;
        }
        if (c == static_cast<char>(k_rx_damaged) || len + 1u >= sizeof(line))
            bad = true;
        else
            line[len++] = c;
    }
    return nullptr;
}
