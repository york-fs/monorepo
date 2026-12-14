/* The display's reload-wait policy (panel_wait.cc) against a fake LTDC: a
 * normal swap is waited for, a stalled LTDC is counted once and then not
 * waited on every frame, and normal waiting resumes once it latches again. */
#include "panel_wait.hh"
#include "hal/ltdc_reload.hh"
#include <gtest/gtest.h>

namespace {
bool s_pending;     /* VBR */
bool s_latches;     /* the fake LTDC completes reloads */
unsigned s_waits;   /* ltdc_wait_reload calls */
uint32_t s_timeout; /* last timeout asked for */
} // namespace

bool ltdc_reload_pending(void) {
    return s_pending;
}

bool ltdc_wait_reload(uint32_t timeout_ms) {
    s_waits++;
    s_timeout = timeout_ms;
    if (s_latches)
        s_pending = false;
    return !s_pending;
}

TEST(PanelWait, BoundedReloadWait) {
    /* Running LTDC: every swap is waited for and latched, nothing counted. */
    s_latches = true;
    for (int i = 0; i < 3; i++) {
        s_pending = true;
        panel_wait_reload();
        ASSERT_TRUE(!s_pending);
    }
    ASSERT_TRUE(s_waits == 3 && s_timeout == PANEL_RELOAD_TIMEOUT_MS && panel_reload_timeouts() == 0);

    /* LTDC stops: the first wait times out and is counted... */
    s_latches = false;
    s_pending = true;
    panel_wait_reload();
    ASSERT_TRUE(s_waits == 4 && panel_reload_timeouts() == 1);
    /* ...later frames return at once instead of spending the timeout again. */
    panel_wait_reload();
    panel_wait_reload();
    ASSERT_TRUE(s_waits == 4 && panel_reload_timeouts() == 1);

    /* The LTDC latches again: normal waiting resumes. */
    s_latches = true;
    s_pending = false;
    panel_wait_reload();
    ASSERT_TRUE(s_waits == 5 && panel_reload_timeouts() == 1);
    s_pending = true;
    panel_wait_reload();
    ASSERT_TRUE(s_waits == 6 && !s_pending);

    /* A second stall is counted again. */
    s_latches = false;
    s_pending = true;
    panel_wait_reload();
    ASSERT_TRUE(panel_reload_timeouts() == 2);
}
