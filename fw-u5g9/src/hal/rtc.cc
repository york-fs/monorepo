#include "rtc.hh"
#include "hal.hh"

namespace {
unsigned bcd(unsigned n) {
    return (n / 10) * 16 + n % 10;
}
unsigned decimal(unsigned n) {
    return (n >> 4) * 10 + (n & 15);
}
volatile uint32_t *backup(unsigned index) {
    return &TAMP->BKP0R + index;
}
} // namespace

bool calendar_ready() {
    return (RCC->BDCR & RCC_BDCR_LSERDY) && (RTC->ICSR & RTC_ICSR_RSF);
}

uint32_t backup_read(unsigned index) {
    return index < BACKUP_REGISTERS ? *backup(index) : 0;
}

bool backup_write(unsigned index, uint32_t value) {
    if (index >= BACKUP_REGISTERS || !(PWR->DBPR & PWR_DBPR_DBP))
        return false;
    *backup(index) = value;
    return *backup(index) == value;
}

bool calendar_read(calendar *result) {
    if (!calendar_ready())
        return false;
    const auto t = RTC->TR;
    const auto d = RTC->DR; // Release shadow register lock.
    *result = {decimal((d >> 16) & 255), decimal((d >> 8) & 31),  decimal(d & 63), (d >> 13) & 7,
               decimal((t >> 16) & 63),  decimal((t >> 8) & 127), decimal(t & 127)};
    return true;
}

bool calendar_set(const calendar *value) {
    if (!hal::wait(RCC->BDCR, RCC_BDCR_LSERDY, RCC_BDCR_LSERDY, 1500))
        return false;
    hal::set(RCC->BDCR, RCC_BDCR_RTCSEL_0 | RCC_BDCR_RTCEN);
    RTC->WPR = 0xca;
    RTC->WPR = 0x53;
    hal::set(RTC->ICSR, RTC_ICSR_INIT);
    const bool ready = hal::wait(RTC->ICSR, RTC_ICSR_INITF, RTC_ICSR_INITF, 100);
    if (ready) {
        RTC->PRER = (127u << 16) | 255u;
        RTC->TR = (bcd(value->hour) << 16) | (bcd(value->minute) << 8) | bcd(value->second);
        RTC->DR = (bcd(value->year) << 16) | (value->weekday << 13) | (bcd(value->month) << 8) | bcd(value->day);
    }
    hal::clear(RTC->ICSR, RTC_ICSR_INIT | RTC_ICSR_RSF);
    RTC->WPR = 0xff;
    return ready && hal::wait(RTC->ICSR, RTC_ICSR_RSF, RTC_ICSR_RSF, 100);
}
