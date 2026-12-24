/* The ESP32 link (link_uart.cc) against a fake UART: line assembly, damaged and
 * over-long lines, RX ring overflow, the diagnostics TX reserve and draining
 * the TX ring only while the FIFO has room. */
#include "link_uart.hh"
#include "hal/uart_status.hh"
#include <gtest/gtest.h>

#include <cstring>

namespace {
int s_rx[8192];
unsigned s_rx_n;
unsigned s_rx_i;
unsigned s_fifo_room;
unsigned char s_sent[65536];
unsigned s_sent_n;
bool s_tx_irq;
bool s_started;
char s_queued[65536];
unsigned s_queued_n;

/* Queue received bytes (or UART_RX_* codes) and run the interrupt once. */
void receive(const char *text) {
    s_rx_n = s_rx_i = 0;
    while (*text)
        s_rx[s_rx_n++] = static_cast<unsigned char>(*text++);
    link_uart_irq();
}

void receive_code(int code) {
    s_rx_n = s_rx_i = 0;
    s_rx[s_rx_n++] = code;
    link_uart_irq();
}

void expect_line(const char *want) {
    const char *got = link_rx_line();
    ASSERT_TRUE(got && std::strcmp(got, want) == 0);
}

bool queue(bool diag, unsigned len, char fill) {
    char buf[16384];
    std::memset(buf, fill, len);
    const bool ok = diag ? link_send_diag(buf, len) : link_send(buf, len);
    if (ok) {
        std::memcpy(s_queued + s_queued_n, buf, len);
        s_queued_n += len;
    }
    return ok;
}
} // namespace

void board_link_start() {
    s_started = true;
}

int board_link_receive() {
    return s_rx_i < s_rx_n ? s_rx[s_rx_i++] : UART_RX_EMPTY;
}

bool board_link_transmit(uint8_t byte) {
    if (!s_fifo_room)
        return false;
    s_fifo_room--;
    s_sent[s_sent_n++] = byte;
    return true;
}

void board_link_tx_interrupt(bool on) {
    s_tx_irq = on;
}

TEST(LinkUart, Link) {
    link_rx_start();
    ASSERT_TRUE(s_started);

    /* A line split across interrupts; CR LF ends it once; blank lines are skipped. */
    receive("Q1,LI");
    ASSERT_TRUE(link_rx_line() == nullptr);
    receive("ST\r\n\n\r");
    expect_line("Q1,LIST");
    ASSERT_TRUE(link_rx_line() == nullptr);

    /* A framing error or an overrun discards only the line it falls in. */
    receive("T,12");
    receive_code(UART_RX_BAD);
    receive("34\nK,BACK\n");
    expect_line("K,BACK");
    ASSERT_TRUE(link_rx_line() == nullptr);
    receive("R,1");
    receive_code(UART_RX_LOST);
    receive("\nK,MARK\n");
    expect_line("K,MARK");
    ASSERT_TRUE(g_link_rx_errors == 2 && g_link_rx_dropped_lines == 2);

    /* 95 characters fit the 96-byte line buffer; 96 are dropped. */
    char longest[LINK_LINE_MAX + 2];
    std::memset(longest, 'a', sizeof(longest));
    longest[LINK_LINE_MAX - 1] = '\n';
    longest[LINK_LINE_MAX] = '\0';
    receive(longest);
    ASSERT_TRUE(std::strlen(link_rx_line()) == LINK_LINE_MAX - 1u);
    longest[LINK_LINE_MAX - 1] = 'a';
    longest[LINK_LINE_MAX] = '\n';
    longest[LINK_LINE_MAX + 1] = '\0';
    receive(longest);
    ASSERT_TRUE(link_rx_line() == nullptr && g_link_rx_dropped_lines == 3);

    /* The 4 KiB RX ring holds 4095 bytes. The rest are counted as overflow. */
    s_rx_n = s_rx_i = 0;
    for (unsigned i = 0; i < 4100; i++)
        s_rx[s_rx_n++] = 'x';
    link_uart_irq();
    ASSERT_TRUE(g_link_rx_overflows == 5);
    ASSERT_TRUE(link_rx_line() == nullptr);
    receive("\nOK\n");
    expect_line("OK");
    ASSERT_TRUE(g_link_rx_dropped_lines == 4);

    /* Bytes lost to a full ring in the middle of a line: the two halves must
     * not join up into a line that looks whole. */
    s_rx_n = s_rx_i = 0;
    for (unsigned i = 0; i < 4095 - 5; i++)
        s_rx[s_rx_n++] = '\n';
    for (const char *p = "R,00020003,E,0,\nR,0"; *p; p++)
        s_rx[s_rx_n++] = static_cast<unsigned char>(*p);
    link_uart_irq();
    ASSERT_TRUE(link_rx_line() == nullptr);
    receive("8020103,E,0,\nOK\n");
    expect_line("OK");
    ASSERT_TRUE(g_link_rx_dropped_lines == 5);

    /* Diagnostics leave LINK_TX_RESERVED bytes for protocol replies. Nothing drains. */
    s_fifo_room = 0;
    ASSERT_TRUE(queue(true, 10000, 'd'));
    ASSERT_TRUE(s_tx_irq);
    ASSERT_TRUE(!queue(true, 300, 'e') && g_link_tx_dropped_lines == 1);
    ASSERT_TRUE(queue(false, 300, 'p'));
    ASSERT_TRUE(!queue(false, 6084, 'q') && g_link_tx_dropped_lines == 2);
    ASSERT_TRUE(queue(false, 6083, 'r')); /* exactly fills the 16383 usable bytes */
    ASSERT_TRUE(!queue(false, 1, 's'));

    /* The interrupt writes only while the FIFO has room and stays enabled until empty. */
    s_fifo_room = 100;
    s_rx_n = s_rx_i = 0;
    link_uart_irq();
    ASSERT_TRUE(s_sent_n == 100 && s_tx_irq);
    s_fifo_room = 1u << 20;
    link_uart_irq();
    ASSERT_TRUE(!s_tx_irq && s_sent_n == s_queued_n);
    ASSERT_TRUE(std::memcmp(s_sent, s_queued, s_queued_n) == 0);

    /* After the indexes wrap, output stays in order. */
    ASSERT_TRUE(queue(false, 50, 'w') && s_tx_irq);
    link_uart_irq();
    ASSERT_TRUE(!s_tx_irq && s_sent_n == s_queued_n && std::memcmp(s_sent, s_queued, s_queued_n) == 0);
}
