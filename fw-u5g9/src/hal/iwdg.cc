#include "iwdg.hh"
#include "hal.hh"

namespace {
constexpr uint32_t k_key_reload = 0xaaaa;
constexpr uint32_t k_key_enable = 0xcccc;
constexpr uint32_t k_key_write_access = 0x5555;
constexpr uint32_t k_prescaler_256 = 6;
constexpr uint32_t k_count_ms = 8; // LSI 32 kHz / 256
constexpr uint32_t k_max_reload = 0xfff;
constexpr unsigned k_early_wait_loops = 200000;

bool start_iwdg(uint32_t timeout_ms, bool use_tick) {
    const uint32_t counts = timeout_ms / k_count_ms;
    if (counts == 0 || counts > k_max_reload + 1)
        return false;
    hal::set(DBGMCU->APB1FZR1, DBGMCU_APB1FZR1_DBG_IWDG_STOP);
    IWDG->KR = k_key_enable; // starts the LSI too
    IWDG->KR = k_key_write_access;
    IWDG->PR = k_prescaler_256;
    IWDG->RLR = counts - 1;
    // The new values take a few LSI cycles to reach the IWDG clock domain.
    bool updated = false;
    if (use_tick) {
        updated = hal::wait(IWDG->SR, IWDG_SR_PVU | IWDG_SR_RVU, 0, 100);
    } else {
        for (unsigned n = 0; n < k_early_wait_loops; ++n) {
            if ((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) == 0) {
                updated = true;
                break;
            }
        }
    }
    IWDG->KR = k_key_reload;
    return updated;
}
} // namespace

void hal::iwdg_start_early(uint32_t timeout_ms) {
    static_cast<void>(start_iwdg(timeout_ms, false));
}

bool iwdg_start(uint32_t timeout_ms) {
    return start_iwdg(timeout_ms, true);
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
