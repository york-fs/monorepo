#pragma once
#include "hal.hh"
#include "ltdc_reload.hh"
namespace hal::ltdc {
void init(uint16_t *pixels);
void swap(uint16_t *pixels);
} // namespace hal::ltdc
