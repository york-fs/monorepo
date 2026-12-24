#include "hal.hh"
#include "hal/rtc.hh"

extern "C" void SystemInit() {
    // Called by Reset_Handler before data initialisation.
    SCB->CPACR = SCB->CPACR | (0xfu << 20);
    SCB->VTOR = FLASH_BASE;
    __DSB();
    __ISB();
}

// A fault has no way back: reset at once instead of waiting for the watchdog,
// and leave the faulting address for the next boot to report.
extern "C" [[gnu::used, noreturn]] void hal_hard_fault(const uint32_t *frame) {
    (&TAMP->BKP0R)[BACKUP_HARD_FAULT] = frame[6];
    __DSB();
    NVIC_SystemReset();
}
extern "C" [[gnu::naked]] void HardFault_Handler() {
    __asm volatile("mrs r0, msp\n b hal_hard_fault");
}

void hal::irq_enable(IRQn_Type irq, unsigned priority) {
    NVIC_SetPriority(irq, priority);
    NVIC_ClearPendingIRQ(irq);
    NVIC_EnableIRQ(irq);
}

bool hal::wait(volatile const uint32_t &reg, uint32_t mask, uint32_t value, uint32_t timeout_ms) {
    const auto start = uptime_ms();
    while ((reg & mask) != value) {
        if (uptime_ms() - start >= timeout_ms)
            return false;
    }
    return true;
}

extern void app_main();
int main() {
    NVIC_SetPriorityGrouping(3);
    app_main();
    for (;;)
        __WFI();
}
