/*
 * LCD: LVGL display driver on the LTDC (layer 0, RGB565,
 * 800 x 480). See hal/ltdc.cc for the tested panel timing.
 *
 * Two full framebuffers in internal SRAM, LVGL direct render mode. When LVGL
 * finishes a frame, the LTDC layer address is switched at the next vertical
 * blank, and LVGL waits for that switch before drawing again, so it never
 * draws into the buffer on screen.
 */
#include "lcd.hh"

#include "board.hh"
#include "hal/dma2d.hh"
#include "lvgl.h"
#include "panel_wait.hh"

namespace {
constexpr uint32_t k_lcd_w = 800;
constexpr uint32_t k_lcd_h = 480;

alignas(32) uint16_t s_fb[2][k_lcd_w * k_lcd_h];
lv_display_t *s_disp;
volatile uint32_t s_frames; // completed frames, for the boot report

uint32_t tick_cb() {
    return uptime_ms();
}

void flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px) {
    (void)area;
    if (!lv_display_flush_is_last(disp)) {
        lv_display_flush_ready(disp);
        return;
    }
    panel_swap(reinterpret_cast<uint16_t *>(px));
    s_frames = s_frames + 1;
}

/* LVGL calls this before drawing the next frame. The reload is latched at
 * vertical blank: at most one frame (~16 ms). CAN and UART input keep
 * queueing in their interrupts meanwhile. */
void flush_wait_cb(lv_display_t *disp) {
    (void)disp;
    panel_wait_reload();
}
} // namespace

uint32_t lcd_frame_count(void) {
    return s_frames;
}

/* Blend the boot animation tiles directly into the RGB565 buffer. */
bool lcd_blend_a8(uint16_t *dst, uint32_t dst_stride_px, const uint8_t *src, uint32_t src_stride, uint32_t w,
                  uint32_t h, uint32_t rgb888, uint8_t opa) {
    return dma2d_blend_a8(dst, dst_stride_px, src, src_stride, w, h, rgb888, opa);
}

uint32_t lcd_reload_timeouts(void) {
    return panel_reload_timeouts();
}

void lcd_set_backlight(uint32_t percent) {
    if (percent > 100u)
        percent = 100u;
    const uint32_t period = board_pwm_period();
    board_pwm_set(period * percent / 100u);
}

void lcd_set_backlight_fraction(float f) {
    if (f < 0.0f)
        f = 0.0f;
    if (f > 1.0f)
        f = 1.0f;
    const uint32_t full = board_pwm_period() * LCD_BACKLIGHT_PERCENT / 100u;
    board_pwm_set(static_cast<uint32_t>(f * static_cast<float>(full) + 0.5f));
}

void lcd_set_backlight_level(uint8_t level) {
    const uint32_t period = board_pwm_period();
    board_pwm_set(period * LCD_BACKLIGHT_PERCENT / 100u * level / 255u);
}

void lcd_init(void) {
    // Black before enabling the panel: the boot animation starts from black.
    for (uint32_t i = 0; i < k_lcd_w * k_lcd_h; i++)
        s_fb[0][i] = 0x0000u;
    board_panel_enable(s_fb[0]);
    /* Backlight off: boot_screen turns it on once there is something to show
     * (lit black glowed for the ~95 ms the UI takes to build). */
    lcd_set_backlight(0);

    lv_init();
    lv_tick_set_cb(tick_cb);
    s_disp = lv_display_create(k_lcd_w, k_lcd_h);
    lv_display_set_color_format(s_disp, LV_COLOR_FORMAT_RGB565);
    lv_display_set_buffers(s_disp, s_fb[0], s_fb[1], sizeof s_fb[0], LV_DISPLAY_RENDER_MODE_DIRECT);
    lv_display_set_flush_cb(s_disp, flush_cb);
    lv_display_set_flush_wait_cb(s_disp, flush_wait_cb);
}

void lcd_poll(void) {
    lv_timer_handler();
}
