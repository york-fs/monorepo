#include "profile.hh"
#include "hal.hh"

// Linker script: the main stack is the top _Min_Stack_Size bytes of RAM.
extern "C" uint32_t _sstack[], _estack[];

namespace {
constexpr uint32_t k_paint = 0x5AA5C33Cu;
constexpr uint32_t k_margin_words = 16; // left below the live stack pointer
} // namespace

void profile_start() {
    hal::set(DCB->DEMCR, DCB_DEMCR_TRCENA_Msk);
    DWT->CYCCNT = 0;
    hal::set(DWT->CTRL, DWT_CTRL_CYCCNTENA_Msk);
    // Everything below the stack pointer is free. An interrupt that uses it
    // meanwhile only overwrites paint, which then counts as used.
    auto *const sp = reinterpret_cast<uint32_t *>(__get_MSP());
    for (uint32_t *p = _sstack; p < sp - k_margin_words; ++p)
        *p = k_paint;
}

uint32_t profile_cycles() {
    return DWT->CYCCNT;
}

uint32_t profile_us(uint32_t cycles) {
    return cycles / (SystemCoreClock / 1000000u);
}

uint32_t profile_stack_peak() {
    // Usage only grows downwards, so the first overwritten word from the
    // bottom marks the deepest point. About 4,000 reads at most.
    const uint32_t *p = _sstack;
    while (p < _estack && *p == k_paint)
        ++p;
    return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(_estack) - reinterpret_cast<uintptr_t>(p));
}

uint32_t profile_stack_size() {
    return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(_estack) - reinterpret_cast<uintptr_t>(_sstack));
}
