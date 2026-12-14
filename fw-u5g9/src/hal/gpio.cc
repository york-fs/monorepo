#include "gpio.hh"

void hal::gpio::configure(GPIO_TypeDef *port, uint16_t pins, Mode mode, unsigned af, Pull pull, bool fast) {
    for (unsigned i = 0; i < 16; ++i) {
        if (!(pins & (1u << i)))
            continue;
        const unsigned pos = 2 * i;
        const unsigned shift = 4 * (i % 8);
        if (mode == Mode::Alternate)
            modify(port->AFR[i / 8], 15u << shift, af << shift);
        clear(port->OTYPER, 1u << i);
        modify(port->OSPEEDR, 3u << pos, (fast ? 2u : 0u) << pos);
        modify(port->PUPDR, 3u << pos, unsigned(pull) << pos);
        modify(port->MODER, 3u << pos, unsigned(mode) << pos);
    }
}
