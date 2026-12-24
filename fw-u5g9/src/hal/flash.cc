#include "flash.hh"
#include "hal.hh"

namespace {
constexpr uint32_t k_errors = FLASH_NSSR_OPERR | FLASH_NSSR_PROGERR | FLASH_NSSR_WRPERR | FLASH_NSSR_PGAERR |
                              FLASH_NSSR_SIZERR | FLASH_NSSR_PGSERR;
// Bank 2 of the 4 MiB U5G9: 256 pages of 8 KiB.
constexpr uintptr_t k_bank2 = 0x08200000;
constexpr uintptr_t k_end = 0x08400000;
// Only the linker-reserved persistent region may be written, never program flash.
extern "C" const uint8_t _persistent_start[], _persistent_end[];
bool idle() {
    return hal::wait(FLASH->NSSR, FLASH_NSSR_BSY | FLASH_NSSR_WDW, 0, 500);
}
} // namespace

// Power lost during a settings save can leave an uncorrectable ECC error in the
// page. Reading it raises an NMI at every boot: clear the error and let the
// record's CRC reject the data. Anything else is not recoverable.
extern "C" void NMI_Handler() {
    const uint32_t eccr = FLASH->ECCR;
    const uintptr_t address = (eccr & FLASH_ECCR_BK_ECC ? k_bank2 : FLASH_BASE) + (eccr & FLASH_ECCR_ADDR_ECC);
    if (!(eccr & FLASH_ECCR_ECCD) || address < reinterpret_cast<uintptr_t>(_persistent_start) ||
        address >= reinterpret_cast<uintptr_t>(_persistent_end))
        NVIC_SystemReset();
    hal::set(FLASH->ECCR, FLASH_ECCR_ECCD);
    __DSB();
}

bool flash_write_page(const void *page, const uint32_t *words, unsigned quad_words) {
    const auto address = reinterpret_cast<uintptr_t>(page);
    const auto first = reinterpret_cast<uintptr_t>(_persistent_start);
    const auto last = reinterpret_cast<uintptr_t>(_persistent_end);
    if (address < k_bank2 || address >= k_end || address < first || address + FLASH_PAGE_BYTES > last ||
        address % FLASH_PAGE_BYTES || quad_words == 0 || quad_words > FLASH_PAGE_BYTES / FLASH_QUAD_WORD ||
        (FLASH->OPTR & FLASH_OPTR_SWAP_BANK) || !idle())
        return false;
    if (FLASH->NSCR & FLASH_NSCR_LOCK) {
        FLASH->NSKEYR = 0x45670123;
        FLASH->NSKEYR = 0xcdef89ab;
        if (FLASH->NSCR & FLASH_NSCR_LOCK)
            return false;
    }
    FLASH->NSSR = k_errors | FLASH_NSSR_EOP;
    FLASH->NSCR = FLASH_NSCR_PER | FLASH_NSCR_BKER | ((address - k_bank2) / FLASH_PAGE_BYTES << FLASH_NSCR_PNB_Pos);
    hal::set(FLASH->NSCR, FLASH_NSCR_STRT);
    bool ok = idle() && !(FLASH->NSSR & k_errors);
    if (ok) {
        FLASH->NSSR = FLASH_NSSR_EOP;
        FLASH->NSCR = FLASH_NSCR_PG;
        auto dst = reinterpret_cast<volatile uint32_t *>(address);
        for (unsigned q = 0; ok && q < quad_words; ++q) {
            // The four words of a quad-word must reach the flash back to back.
            const auto mask = __get_PRIMASK();
            __disable_irq();
            for (unsigned i = 0; i < 4; ++i)
                dst[4 * q + i] = words[4 * q + i];
            __DSB();
            __set_PRIMASK(mask);
            ok = idle() && !(FLASH->NSSR & k_errors);
        }
    }
    FLASH->NSCR = FLASH_NSCR_LOCK;
    ICACHE->FCR = ICACHE_FCR_CBSYENDF;
    hal::set(ICACHE->CR, ICACHE_CR_CACHEINV);
    return hal::wait(ICACHE->SR, ICACHE_SR_BSYENDF, ICACHE_SR_BSYENDF, 100) && ok &&
           __builtin_memcmp(page, words, quad_words * FLASH_QUAD_WORD) == 0;
}
