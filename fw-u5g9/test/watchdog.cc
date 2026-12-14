/* The monitor's watchdog policy (watchdog.cc) against a fake IWDG and reset
 * flags: cause names and their precedence, the 8 s timeout and kicks. */
#include "watchdog.hh"
#include "hal/iwdg.hh"
#include <gtest/gtest.h>

#include <cstring>

namespace {
uint32_t s_flags, s_takes, s_timeout, s_kicks;

void expect(uint32_t flags, const char *name) {
    ASSERT_TRUE(std::strcmp(watchdog_cause_name(flags), name) == 0);
}
} // namespace

bool iwdg_start(uint32_t timeout_ms) {
    s_timeout = timeout_ms;
    return true;
}

void iwdg_kick(void) {
    s_kicks++;
}

uint32_t reset_flags_take(void) {
    s_takes++;
    const uint32_t f = s_flags;
    s_flags = 0;
    return f;
}

TEST(Watchdog, CausesAndKicks) {
    /* Before capture: no cause read yet. */
    ASSERT_TRUE(std::strcmp(watchdog_reset_cause(), "other") == 0);

    /* Single flags. */
    expect(0, "other");
    expect(RESET_FLAG_PIN, "reset pin");
    expect(RESET_FLAG_BROWNOUT, "power-on");
    expect(RESET_FLAG_SOFTWARE, "software");
    expect(RESET_FLAG_LOW_POWER, "low-power");
    expect(RESET_FLAG_WATCHDOG, "watchdog");

    /* Internal resets also set the pin flag: the specific cause wins. */
    expect(RESET_FLAG_PIN | RESET_FLAG_BROWNOUT, "power-on");
    expect(RESET_FLAG_PIN | RESET_FLAG_SOFTWARE, "software");
    expect(RESET_FLAG_PIN | RESET_FLAG_LOW_POWER, "low-power");
    expect(RESET_FLAG_PIN | RESET_FLAG_WATCHDOG, "watchdog");

    /* Precedence: watchdog > low-power > software > power-on > pin. */
    expect(RESET_FLAG_WATCHDOG | RESET_FLAG_SOFTWARE | RESET_FLAG_BROWNOUT | RESET_FLAG_PIN, "watchdog");
    expect(RESET_FLAG_LOW_POWER | RESET_FLAG_SOFTWARE | RESET_FLAG_BROWNOUT, "low-power");
    expect(RESET_FLAG_SOFTWARE | RESET_FLAG_BROWNOUT, "software");
    expect(RESET_FLAG_WATCHDOG | RESET_FLAG_LOW_POWER, "watchdog");

    /* Capture reads and clears the flags once, then keeps the name. */
    s_flags = RESET_FLAG_PIN | RESET_FLAG_WATCHDOG;
    watchdog_capture_reset_cause();
    ASSERT_TRUE(s_takes == 1 && s_flags == 0);
    ASSERT_TRUE(std::strcmp(watchdog_reset_cause(), "watchdog") == 0);
    ASSERT_TRUE(std::strcmp(watchdog_reset_cause(), "watchdog") == 0 && s_takes == 1);

    /* The product's timeout and kicks reach the HAL. */
    watchdog_start();
    ASSERT_TRUE(s_timeout == WATCHDOG_TIMEOUT_MS && s_timeout == 8000u);
    watchdog_kick();
    watchdog_kick();
    ASSERT_TRUE(s_kicks == 2);
}
