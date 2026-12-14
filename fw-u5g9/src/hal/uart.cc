#include "uart.hh"

void hal::uart::init(USART_TypeDef *port, uint32_t clock, uint32_t baud) {
    port->CR1 = 0;
    port->BRR = (clock + baud / 2) / baud;
    port->CR1 = USART_CR1_FIFOEN | USART_CR1_RE | USART_CR1_TE | USART_CR1_RXNEIE_RXFNEIE | USART_CR1_UE;
}

int hal::uart::receive(USART_TypeDef *port) {
    // FE/NE/PE describe the byte at the head of the RX FIFO, so read ISR first.
    const uint32_t isr = port->ISR;
    if (isr & USART_ISR_ORE) {
        port->ICR = USART_ICR_ORECF;
        return UART_RX_LOST;
    }
    if (!(isr & USART_ISR_RXNE_RXFNE))
        return UART_RX_EMPTY;
    const auto byte = static_cast<uint8_t>(port->RDR);
    if (isr & (USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
        port->ICR = USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
        return UART_RX_BAD;
    }
    return byte;
}

bool hal::uart::transmit(USART_TypeDef *port, uint8_t byte) {
    if (!(port->ISR & USART_ISR_TXE_TXFNF))
        return false;
    port->TDR = byte;
    return true;
}

void hal::uart::tx_interrupt(USART_TypeDef *port, bool on) {
    // CR1 is also changed by the interrupt handler: keep the read-modify-write whole.
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (on)
        set(port->CR1, USART_CR1_TXEIE_TXFNFIE);
    else
        clear(port->CR1, USART_CR1_TXEIE_TXFNFIE);
    __set_PRIMASK(mask);
}
