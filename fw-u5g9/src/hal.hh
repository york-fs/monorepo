#pragma once
#include <cstdint>
#include <stm32u5g9xx.h>

namespace hal {
inline void set(volatile uint32_t &reg, uint32_t mask) {
    reg = reg | mask;
}
inline void clear(volatile uint32_t &reg, uint32_t mask) {
    reg = reg & ~mask;
}
inline void modify(volatile uint32_t &reg, uint32_t mask, uint32_t value) {
    reg = (reg & ~mask) | value;
}
inline void enable(volatile uint32_t &reg, uint32_t mask) {
    set(reg, mask);
    [[maybe_unused]] const uint32_t readback = reg;
    __DSB();
}
void clock_init();
void iwdg_start_early(uint32_t timeout_ms);
void irq_enable(IRQn_Type irq, unsigned priority);
bool wait(volatile const uint32_t &reg, uint32_t mask, uint32_t value, uint32_t timeout_ms);
} // namespace hal
#include "hal/time.hh"
