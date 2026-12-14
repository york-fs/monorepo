#pragma once
#include "hal.hh"
#include "uart_status.hh"
namespace hal::uart {
// FIFO mode, 8N1, RX FIFO-not-empty interrupt enabled.
void init(USART_TypeDef *port, uint32_t clock, uint32_t baud);
// Next received byte or a UART_RX_* code. Clears the error flags it reports.
int receive(USART_TypeDef *port);
// Writes one byte if the TX FIFO has room.
bool transmit(USART_TypeDef *port, uint8_t byte);
// TX FIFO-not-full interrupt. Safe from thread mode and from handlers.
void tx_interrupt(USART_TypeDef *port, bool on);
} // namespace hal::uart
