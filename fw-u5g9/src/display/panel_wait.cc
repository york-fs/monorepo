#include "panel_wait.hh"

#include "hal/ltdc_reload.hh"

namespace {
bool s_stalled;      // the last wait timed out
uint32_t s_timeouts; // since boot
} // namespace

void panel_wait_reload(void) {
    // Still stalled: don't spend another timeout on every frame.
    if (s_stalled && ltdc_reload_pending())
        return;
    s_stalled = !ltdc_wait_reload(PANEL_RELOAD_TIMEOUT_MS);
    if (s_stalled)
        s_timeouts++;
}

uint32_t panel_reload_timeouts(void) {
    return s_timeouts;
}
