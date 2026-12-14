#include "hal.hh"

namespace {
// SysTick is unavailable while switching SYSCLK. Leave the failed stage
// visible via SWD rather than running peripherals from an unknown clock.
constexpr uint32_t k_clock_fault_magic = 0xc10cf000u;
constexpr unsigned k_clock_fault_reg = 1; // TAMP->BKP1R (BKP0R is owned by rtc_clock)
volatile unsigned s_clock_fault;
void ready(volatile const uint32_t &reg, uint32_t bits, unsigned stage) {
    for (unsigned n = 0; n < 2000000; ++n) {
        if ((reg & bits) == bits)
            return;
    }
    s_clock_fault = stage;
    RCC->AHB3ENR |= RCC_AHB3ENR_PWREN;
    PWR->DBPR |= PWR_DBPR_DBP;
    RCC->APB3ENR |= RCC_APB3ENR_RTCAPBEN;
    [[maybe_unused]] const uint32_t readback = RCC->APB3ENR;
    __DSB();
    (&TAMP->BKP0R)[k_clock_fault_reg] = k_clock_fault_magic | (stage & 0xffu);
    for (;;)
        __WFI();
}
} // namespace

uint32_t SystemCoreClock = 4000000;

void hal::clock_init() {
    hal::iwdg_start_early(8000);
    enable(RCC->AHB3ENR, RCC_AHB3ENR_PWREN);
    set(PWR->CR3, PWR_CR3_REGSEL);
    ready(PWR->SVMSR, PWR_SVMSR_REGS, 1);
    set(PWR->VOSR, PWR_VOSR_VOS | PWR_VOSR_BOOSTEN);
    ready(PWR->VOSR, PWR_VOSR_VOSRDY, 2);
    ready(PWR->SVMSR, PWR_SVMSR_ACTVOSRDY, 3);
    set(PWR->DBPR, PWR_DBPR_DBP);
    ready(PWR->DBPR, PWR_DBPR_DBP, 4);
    set(RCC->BDCR, RCC_BDCR_LSEON);
    set(RCC->CR, RCC_CR_HSION | RCC_CR_HSI48ON);
    ready(RCC->CR, RCC_CR_HSIRDY | RCC_CR_HSI48RDY, 5);

    modify(RCC->ICSCR3, RCC_ICSCR3_HSITRIM, 16u << RCC_ICSCR3_HSITRIM_Pos);
    // HSI16 / 1 * 20, Q / 4 = 80 MHz, R / 2 = 160 MHz.
    clear(PWR->VOSR, PWR_VOSR_BOOSTEN);
    RCC->PLL1CFGR = RCC_PLL1CFGR_PLL1SRC_1 | RCC_PLL1CFGR_PLL1RGE | RCC_PLL1CFGR_PLL1REN | RCC_PLL1CFGR_PLL1QEN;
    RCC->PLL1DIVR =
        19u | (1u << RCC_PLL1DIVR_PLL1P_Pos) | (3u << RCC_PLL1DIVR_PLL1Q_Pos) | (1u << RCC_PLL1DIVR_PLL1R_Pos);
    set(PWR->VOSR, PWR_VOSR_BOOSTEN);
    // HSI16 / 2 * 30 / 8 = 30 MHz LTDC.
    RCC->PLL3CFGR =
        RCC_PLL3CFGR_PLL3SRC_1 | RCC_PLL3CFGR_PLL3RGE | RCC_PLL3CFGR_PLL3REN | (1u << RCC_PLL3CFGR_PLL3M_Pos);
    RCC->PLL3DIVR =
        29u | (1u << RCC_PLL3DIVR_PLL3P_Pos) | (1u << RCC_PLL3DIVR_PLL3Q_Pos) | (7u << RCC_PLL3DIVR_PLL3R_Pos);
    set(RCC->CR, RCC_CR_PLL1ON | RCC_CR_PLL3ON);
    ready(RCC->CR, RCC_CR_PLL1RDY | RCC_CR_PLL3RDY, 6);
    ready(PWR->VOSR, PWR_VOSR_BOOSTRDY, 7);
    modify(FLASH->ACR, FLASH_ACR_LATENCY, 4u);
    ready(FLASH->ACR, 4u, 8);
    modify(RCC->CFGR1, RCC_CFGR1_SW, RCC_CFGR1_SW_0 | RCC_CFGR1_SW_1);
    ready(RCC->CFGR1, RCC_CFGR1_SWS_0 | RCC_CFGR1_SWS_1, 9);
    SystemCoreClock = 160000000;
    modify(RCC->CCIPR1, RCC_CCIPR1_FDCANSEL | RCC_CCIPR1_ICLKSEL, RCC_CCIPR1_FDCANSEL_0);
    clear(RCC->CCIPR2, RCC_CCIPR2_SDMMCSEL | RCC_CCIPR2_LTDCSEL);
    set(FLASH->ACR, FLASH_ACR_PRFTEN);
    set(ICACHE->CR, ICACHE_CR_EN);
}
