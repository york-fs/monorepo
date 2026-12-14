/*
 * Start-up animation: the York Formula Student logo sequence in display/boot/,
 * the 60 fps version (Finn, 10/12/2026): A8 tiles recoloured at draw time,
 * one full needle turn, frames clocked from LVGL's refresh. The black -> navy
 * fade is done with the backlight PWM, as a colour fade only has ~11 steps in
 * RGB565. yfs_boot.c has a direct-to-framebuffer fast path added (see its
 * header): through lv_draw_image() the sweep ran at 12-30 fps on this MCU.
 * The tiles are blended by the DMA2D (lcd_blend_a8), the needle by the CPU.
 *
 * It only occupies the LCD. The main loop runs from the first pass as usual:
 * CAN decode, snapshots to the ESP32 (the web live view works), SD logging,
 * file server, inputs and the watchdog. The main UI is built on its own
 * screen before the animation starts and ui_update() keeps it current, so it
 * fades in showing live values. Only a button press cuts it short; faults
 * don't (Finn 06/12).
 *
 * Timeline: animation 3.6 s, logo held 0.4 s, then a fade through black
 * done with the backlight (Finn 10/12/2026): 0.25 s down, the UI swapped in
 * while the panel is dark and shown once its first frame is on the panel,
 * 0.4 s up. LVGL's own screen fade drew the whole UI into an opacity layer,
 * ~100 ms a frame, so it showed as ~3 steps; the backlight fade is smooth
 * and costs nothing. LVGL's refresh and animation timers run at 15 ms while
 * it plays (just under the panel's 15.745 ms frame, so frames lock to vblank)
 * and go back to LV_DEF_REFR_PERIOD afterwards. The sequence is driven by
 * elapsed time, so a slow frame only drops frames, never slows it down.
 */
#include "boot_screen.hh"

#include <cmath>

#include "board.hh"
#include "lcd.hh"
#include "yfs_boot.h"

namespace {
constexpr uint32_t k_hold_ms = 400u;     // logo shown complete before the fade
constexpr uint32_t k_dim_out_ms = 250u;  // backlight down to dark
constexpr uint32_t k_dim_in_ms = 400u;   // and back up on the UI
constexpr uint32_t k_shown_ms = 20u;     // after the UI's first frame is flushed: its swap lands at the next vblank
constexpr uint32_t k_dark_max_ms = 500u; // never stay dark longer, even if no frame is reported
constexpr uint32_t k_boot_refr_ms = 15u; // just under the panel's 15.74 ms frame: locks to vblank

enum class BootState { Off, Playing, Hold, DimOut, Dark, DimIn };

BootState s_state = BootState::Off;
lv_obj_t *s_main;
uint32_t s_t0; // start of the current step
uint32_t s_frames0;
bool s_skipped;
bool s_ended;           // reported by the next boot_screen_poll()
bool s_light_pending;   // no animation: backlight on once the UI is on the panel
uint32_t s_light_at;    // when to turn it on, 0 = first frame not flushed yet
uint32_t s_light_since; // safety: on after k_dark_max_ms whatever happens

void set_periods(uint32_t ms) {
    lv_timer_set_period(lv_display_get_refr_timer(lv_display_get_default()), ms);
    lv_timer_set_period(lv_anim_get_timer(), ms);
}

void done_cb(void *user) {
    (void)user;
    if (s_state != BootState::Playing)
        return;
    s_state = BootState::Hold;
    s_t0 = uptime_ms();
}

// 0..1 over `ms` since s_t0, eased (smootherstep: no jolt at either end)
float fade_progress(uint32_t now_ms, uint32_t ms) {
    const int32_t dt = static_cast<int32_t>(now_ms - s_t0);
    const float u =
        dt <= 0 ? 0.0f : (dt >= static_cast<int32_t>(ms) ? 1.0f : static_cast<float>(dt) / static_cast<float>(ms));
    return u * u * u * (u * (u * 6.0f - 15.0f) + 10.0f);
}

// Perceived brightness 0..1 -> backlight (light output ~ PWM duty, gamma 2.2).
void set_brightness(float b) {
    lcd_set_backlight_fraction(std::pow(b, 2.2f)); // float overload: powf
}

void finish() {
    set_periods(LV_DEF_REFR_PERIOD);
    lcd_set_backlight(LCD_BACKLIGHT_PERCENT); // a skip can land mid backlight fade
    s_state = BootState::Off;
    s_ended = true;
}

// Swap to the main screen immediately and free the boot screen.
void show_main_now() {
    lv_obj_t *old = lv_screen_active();
    lv_screen_load(s_main);
    if (old != s_main)
        lv_obj_delete(old); // stops the animation (yfs_boot's delete handler)
}
} // namespace

void boot_screen_start(lv_obj_t *main_screen, bool play) {
    s_main = main_screen;
    s_skipped = false;
    if (!play) {
        show_main_now();
        s_state = BootState::Off; // nothing to report
        s_light_pending = true;
        s_light_at = 0;
        s_light_since = uptime_ms();
        s_frames0 = lcd_frame_count();
        return;
    }
    lv_obj_t *scr = lv_screen_active();
    lv_obj_remove_style_all(scr);
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    set_periods(k_boot_refr_ms);
    s_state = BootState::Playing;
    yfs_boot_set_backlight_cb(lcd_set_backlight_level);
    yfs_boot_set_blend_a8_cb(lcd_blend_a8);
    yfs_boot_start(scr, done_cb, nullptr);
}

bool boot_screen_poll(uint32_t now_ms) {
    if (s_light_pending) {
        // first UI frame flushed: its swap lands at the next vblank
        if (s_light_at == 0u && lcd_frame_count() != s_frames0)
            s_light_at = now_ms + k_shown_ms;
        if ((s_light_at != 0u && static_cast<int32_t>(now_ms - s_light_at) >= 0) ||
            static_cast<int32_t>(now_ms - s_light_since) >= static_cast<int32_t>(k_dark_max_ms)) {
            lcd_set_backlight(LCD_BACKLIGHT_PERCENT);
            s_light_pending = false;
        }
    }
    switch (s_state) {
    case BootState::Hold:
        if (static_cast<int32_t>(now_ms - s_t0) >= static_cast<int32_t>(k_hold_ms)) {
            s_state = BootState::DimOut;
            s_t0 = now_ms;
        }
        break;
    case BootState::DimOut: {
        const float p = fade_progress(now_ms, k_dim_out_ms);
        set_brightness(1.0f - p);
        if (p >= 1.0f) {
            /* Dark: swap in the UI. Its first full draw (~100 ms) happens
             * unseen; the fade up starts once that frame is on the panel. */
            show_main_now();
            s_frames0 = lcd_frame_count();
            s_state = BootState::Dark;
            s_t0 = now_ms;
        }
        break;
    }
    case BootState::Dark:
        if (lcd_frame_count() != s_frames0 ||
            static_cast<int32_t>(now_ms - s_t0) >= static_cast<int32_t>(k_dark_max_ms)) {
            s_state = BootState::DimIn;
            s_t0 = now_ms + k_shown_ms;
        }
        break;
    case BootState::DimIn: {
        const float p = fade_progress(now_ms, k_dim_in_ms);
        set_brightness(p);
        if (p >= 1.0f)
            finish();
        break;
    }
    default:
        break;
    }
    const bool ended = s_ended;
    s_ended = false;
    return ended;
}

bool boot_screen_active(void) {
    return s_state != BootState::Off;
}

void boot_screen_skip(void) {
    if (s_state != BootState::Playing && s_state != BootState::Hold && s_state != BootState::DimOut)
        return; // nothing playing, or the UI is already coming up (<= 0.4 s)
    s_skipped = true;
    show_main_now();
    finish();
}

bool boot_screen_was_skipped(void) {
    return s_skipped;
}
