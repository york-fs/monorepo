#pragma once
#include "hal.hh"

namespace hal::gpio {
enum class Pull { None, Up, Down };
enum class Mode { Input, Output, Alternate };
void configure(GPIO_TypeDef *port, uint16_t pins, Mode mode, unsigned af = 0, Pull pull = Pull::None,
               bool fast = false);
} // namespace hal::gpio
