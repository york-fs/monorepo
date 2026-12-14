#include "rtc_clock.hh"

#include <cstdio>

#include "hal/rtc.hh"

namespace {
// Backup register 0 holds this while the RTC has been set. It lives in the
// backup domain, so it survives resets but not power loss without VBAT.
constexpr unsigned k_valid_register = 0;
constexpr uint32_t k_valid_magic = 0xc4a2610b;
// 2026-01-01 .. 2099-12-31: before is not a real clock; from 2100 the
// two-digit BCD year can't hold it (and seconds would overflow 32 bits).
constexpr uint64_t k_first_ms = 1767225600000;
constexpr uint64_t k_end_ms = 4102444800000;
// A browser clock this close to the RTC is not applied.
constexpr int64_t k_ignore_s = 2;
constexpr uint32_t k_day_s = 86400;

struct Date {
    int32_t year;
    uint32_t month, day;
};

// Days since 1970-01-01 <-> civil date (Howard Hinnant's algorithms).
constexpr int32_t days_from_civil(int32_t y, uint32_t m, uint32_t d) {
    y -= m <= 2 ? 1 : 0;
    const int32_t era = (y >= 0 ? y : y - 399) / 400;
    const auto yoe = static_cast<uint32_t>(y - era * 400);
    const uint32_t doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;
    const uint32_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + static_cast<int32_t>(doe) - 719468;
}

constexpr Date civil_from_days(int32_t z) {
    z += 719468;
    const int32_t era = (z >= 0 ? z : z - 146096) / 146097;
    const auto doe = static_cast<uint32_t>(z - era * 146097);
    const uint32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const uint32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const uint32_t mp = (5 * doy + 2) / 153;
    const uint32_t m = mp < 10 ? mp + 3 : mp - 9;
    return {static_cast<int32_t>(yoe) + era * 400 + (m <= 2 ? 1 : 0), m, doy - (153 * mp + 2) / 5 + 1};
}

constexpr bool round_trip(int32_t y, uint32_t m, uint32_t d) {
    const Date date = civil_from_days(days_from_civil(y, m, d));
    return date.year == y && date.month == m && date.day == d;
}

static_assert(days_from_civil(1970, 1, 1) == 0);
static_assert(days_from_civil(2026, 1, 1) == static_cast<int32_t>(k_first_ms / 1000 / k_day_s));
static_assert(days_from_civil(2028, 2, 29) == 21243);
static_assert(days_from_civil(2028, 3, 1) == 21244);
static_assert(days_from_civil(2099, 12, 31) == static_cast<int32_t>(k_end_ms / 1000 / k_day_s) - 1);
static_assert(round_trip(2026, 1, 1) && round_trip(2026, 12, 31) && round_trip(2028, 2, 29));
static_assert(round_trip(2100, 2, 28) && round_trip(2100, 3, 1) && !round_trip(2100, 2, 29));
static_assert(round_trip(2099, 12, 31) && round_trip(1970, 1, 1));
} // namespace

bool rtc_clock_valid(void) {
    return calendar_ready() && backup_read(k_valid_register) == k_valid_magic;
}

uint32_t rtc_clock_unix(void) {
    if (!rtc_clock_valid())
        return 0;
    calendar date;
    if (!calendar_read(&date))
        return 0;
    const int32_t days = days_from_civil(static_cast<int32_t>(2000 + date.year), date.month, date.day);
    return static_cast<uint32_t>(days) * k_day_s + date.hour * 3600u + date.minute * 60u + date.second;
}

bool rtc_clock_set_unix_ms(uint64_t unix_ms) {
    if (unix_ms < k_first_ms || unix_ms >= k_end_ms)
        return false;
    const auto secs = static_cast<uint32_t>(unix_ms / 1000);
    if (rtc_clock_valid()) {
        const int64_t diff = static_cast<int64_t>(rtc_clock_unix()) - static_cast<int64_t>(secs);
        if (diff >= -k_ignore_s && diff <= k_ignore_s)
            return false;
    }
    const auto days = static_cast<int32_t>(secs / k_day_s);
    const uint32_t sod = secs % k_day_s;
    const Date civil = civil_from_days(days);
    const calendar date = {static_cast<unsigned>(civil.year - 2000),
                           civil.month,
                           civil.day,
                           static_cast<unsigned>((days + 3) % 7 + 1), // 1 = Monday
                           sod / 3600,
                           sod / 60 % 60,
                           sod % 60};
    return calendar_set(&date) && backup_write(k_valid_register, k_valid_magic);
}

void rtc_clock_iso(char *buf, size_t size) {
    const uint32_t s = rtc_clock_unix();
    if (!s) {
        if (size)
            buf[0] = '\0';
        return;
    }
    const Date civil = civil_from_days(static_cast<int32_t>(s / k_day_s));
    const uint32_t sod = s % k_day_s;
    std::snprintf(buf, size, "%04ld-%02lu-%02luT%02lu:%02lu:%02luZ", static_cast<long>(civil.year),
                  static_cast<unsigned long>(civil.month), static_cast<unsigned long>(civil.day),
                  static_cast<unsigned long>(sod / 3600), static_cast<unsigned long>(sod / 60 % 60),
                  static_cast<unsigned long>(sod % 60));
}
