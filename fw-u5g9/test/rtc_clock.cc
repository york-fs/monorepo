/* The monitor's RTC policy (rtc_clock.cc) against a fake calendar and backup
 * registers: validity marker, accepted years, small corrections and calendar
 * conversion including leap days and the 2100 cutoff. */
#include "rtc_clock.hh"
#include "hal/rtc.hh"
#include <gtest/gtest.h>

#include <cstring>

namespace {
bool s_ready = true;
bool s_set_ok = true;
calendar s_cal;
uint32_t s_backup[BACKUP_REGISTERS];

void expect_iso(const char *want) {
    char iso[24];
    rtc_clock_iso(iso, sizeof(iso));
    ASSERT_TRUE(std::strcmp(iso, want) == 0);
}
} // namespace

bool calendar_ready() {
    return s_ready;
}

bool calendar_read(calendar *value) {
    if (!s_ready)
        return false;
    *value = s_cal;
    return true;
}

bool calendar_set(const calendar *value) {
    if (s_set_ok)
        s_cal = *value;
    return s_set_ok;
}

uint32_t backup_read(unsigned index) {
    return index < BACKUP_REGISTERS ? s_backup[index] : 0;
}

bool backup_write(unsigned index, uint32_t value) {
    if (index >= BACKUP_REGISTERS)
        return false;
    s_backup[index] = value;
    return true;
}

TEST(RtcClock, Policy) {
    /* Never set: invalid, no time, no ISO string. */
    ASSERT_TRUE(!rtc_clock_valid() && rtc_clock_unix() == 0);
    expect_iso("");

    /* Outside 2026-01-01 .. 2099-12-31 is rejected and leaves it unset. */
    ASSERT_TRUE(!rtc_clock_set_unix_ms(1767225599999ULL));
    ASSERT_TRUE(!rtc_clock_set_unix_ms(4102444800000ULL));
    ASSERT_TRUE(!rtc_clock_valid());

    /* A failed calendar write does not mark the clock valid. */
    s_set_ok = false;
    ASSERT_TRUE(!rtc_clock_set_unix_ms(1797206399000ULL));
    ASSERT_TRUE(!rtc_clock_valid());
    s_set_ok = true;

    /* 2026-12-13T23:59:59Z, a Sunday. */
    ASSERT_TRUE(rtc_clock_set_unix_ms(1797206399999ULL));
    ASSERT_TRUE(rtc_clock_valid() && rtc_clock_unix() == 1797206399u);
    ASSERT_TRUE(s_cal.year == 26 && s_cal.month == 12 && s_cal.day == 13 && s_cal.weekday == 7);
    expect_iso("2026-12-13T23:59:59Z");

    /* Corrections of 2 s or less are ignored; larger ones are applied. */
    ASSERT_TRUE(!rtc_clock_set_unix_ms(1797206401000ULL));
    ASSERT_TRUE(!rtc_clock_set_unix_ms(1797206397000ULL));
    ASSERT_TRUE(rtc_clock_set_unix_ms(1797206402000ULL));
    expect_iso("2026-12-14T00:00:02Z");

    /* Leap day 2028-02-29T12:00:00Z (Tuesday), then 1 March. */
    ASSERT_TRUE(rtc_clock_set_unix_ms(1835438400000ULL));
    ASSERT_TRUE(s_cal.month == 2 && s_cal.day == 29 && s_cal.weekday == 2);
    expect_iso("2028-02-29T12:00:00Z");
    ASSERT_TRUE(rtc_clock_set_unix_ms(1835524800000ULL));
    expect_iso("2028-03-01T12:00:00Z");

    /* Last accepted second before the two-digit year runs out. */
    ASSERT_TRUE(rtc_clock_set_unix_ms(4102444799999ULL));
    ASSERT_TRUE(s_cal.year == 99);
    expect_iso("2099-12-31T23:59:59Z");

    /* Loss of LSE or calendar sync makes the time invalid again. */
    s_ready = false;
    ASSERT_TRUE(!rtc_clock_valid() && rtc_clock_unix() == 0);
    s_ready = true;

    /* A different value in the marker register (power loss without VBAT). */
    s_backup[0] = 0;
    ASSERT_TRUE(!rtc_clock_valid());
}
