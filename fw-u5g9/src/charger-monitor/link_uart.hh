/* USART1 link to the ESP32: non-blocking printf output and line input. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define LINK_LINE_MAX 96

extern volatile uint32_t g_link_tx_dropped_lines;
extern volatile uint32_t g_link_rx_overflows;
extern volatile uint32_t g_link_rx_errors;
extern volatile uint32_t g_link_rx_dropped_lines;

/* Call before the first printf. */
void link_rx_start(void);
void link_uart_irq(void);

/* Provided by the board: the USART wired to the ESP32 (hal/uart.hh).
 * board_link_receive returns a byte (0-255) or a UART_RX_* code. */
void board_link_start(void);
int board_link_receive(void);
bool board_link_transmit(uint8_t byte);
void board_link_tx_interrupt(bool on);

/* Bytes of the transmit queue that diagnostic output (printf "#" lines and
 * the "F," raw CAN dump) may never use, so J1 snapshots and L1/D1/E1 file
 * replies always find room even under heavy CAN traffic. */
#define LINK_TX_RESERVED 6144u

/* Queue protocol bytes for the ESP32 (J1, L1, D1, E1): all or nothing, may use
 * the whole queue. Returns false (and counts a dropped line) if the transmit
 * queue can't take the whole buffer. */
bool link_send(const char *ptr, uint32_t len);

/* Same, for diagnostics and capture lines: dropped first, because it leaves
 * LINK_TX_RESERVED bytes free for link_send(). printf goes through this. */
bool link_send_diag(const char *ptr, uint32_t len);

/* Next complete received line, or NULL. Valid until the next call. */
const char *link_rx_line(void);
