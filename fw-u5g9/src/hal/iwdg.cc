#include "iwdg.hh"
#include "hal.hh"

namespace {
constexpr uint32_t k_key_reload = 0xaaaa;
constexpr uint32_t k_key_enable = 0xcccc;
constexpr uint32_t k_key_write_access = 0x5555;
constexpr uint32_t k_prescaler_256 = 6;
constexpr uint32_t k_count_ms = 8; // LSI 32 kHz / 256
constexpr uint32_t k_reload = IWDG_TIMEOUT_MS / k_count_ms - 1;
static_assert(k_reload <= 0xfff);
constexpr unsigned k_wait_loops = 200000;
} // namespace

void iwdg_start() {
    hal::set(DBGMCU->APB1FZR1, DBGMCU_APB1FZR1_DBG_IWDG_STOP);
    IWDG->KR = k_key_enable; // starts the LSI too
    IWDG->KR = k_key_write_access;
    IWDG->PR = k_prescaler_256;
    IWDG->RLR = k_reload;
    // The new values take a few LSI cycles to reach the IWDG clock domain.
    for (unsigned n = 0; n < k_wait_loops && (IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)); ++n) {
    }
    IWDG->KR = k_key_reload;
}

void iwdg_kick() {
    IWDG->KR = k_key_reload;
}

uint32_t reset_flags_take() {
    const uint32_t csr = RCC->CSR;
    uint32_t flags = 0;
    if (csr & RCC_CSR_IWDGRSTF)
        flags |= RESET_FLAG_WATCHDOG;
    if (csr & RCC_CSR_LPWRRSTF)
        flags |= RESET_FLAG_LOW_POWER;
    if (csr & RCC_CSR_SFTRSTF)
        flags |= RESET_FLAG_SOFTWARE;
    if (csr & RCC_CSR_BORRSTF)
        flags |= RESET_FLAG_BROWNOUT;
    if (csr & RCC_CSR_PINRSTF)
        flags |= RESET_FLAG_PIN;
    hal::set(RCC->CSR, RCC_CSR_RMVF);
    return flags;
}
