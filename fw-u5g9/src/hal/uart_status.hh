/* Receive results from hal::uart::receive(), for C callers that must not
 * include the device header. A byte is 0-255. */
#pragma once

#define UART_RX_EMPTY (-1) /* RX FIFO empty */
#define UART_RX_LOST (-2)  /* overrun: bytes were lost before the next one */
#define UART_RX_BAD (-3)   /* framing, noise or parity error: the byte was consumed */
