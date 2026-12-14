/* Independent watchdog policy: the timeout, the kick points (callers) and the
 * reset-cause names. The registers are in hal/iwdg. */
#include "watchdog.hh"

#include "hal/iwdg.hh"

volatile uint32_t g_watchdog_test_hang;

namespace {
const char *s_cause = "other";
} // namespace

const char *watchdog_cause_name(uint32_t flags) {
    /* The pin flag is set on every reset (internal resets drive NRST too),
     * so check the specific causes first. */
    if (flags & RESET_FLAG_WATCHDOG)
        return "watchdog";
    if (flags & RESET_FLAG_LOW_POWER)
        return "low-power";
    if (flags & RESET_FLAG_SOFTWARE)
        return "software";
    if (flags & RESET_FLAG_BROWNOUT)
        return "power-on";
    if (flags & RESET_FLAG_PIN)
        return "reset pin";
    return "other";
}

void watchdog_capture_reset_cause(void) {
    s_cause = watchdog_cause_name(reset_flags_take());
}

const char *watchdog_reset_cause(void) {
    return s_cause;
}

void watchdog_start(void) {
    static_cast<void>(iwdg_start(WATCHDOG_TIMEOUT_MS));
}

void watchdog_kick(void) {
    iwdg_kick();
}
