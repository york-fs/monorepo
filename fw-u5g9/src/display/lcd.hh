#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Panel on (backlight off until boot_screen turns it on), LVGL display registered.
 * Call after enabling the LTDC clock and initialising the backlight PWM. */
void lcd_init(void);

/* Run LVGL and complete buffer swaps. Call from the main loop; never blocks. */
void lcd_poll(void);

#define LCD_BACKLIGHT_PERCENT 80u /* normal brightness */

void lcd_set_backlight(uint32_t percent);

/* 0..255 of the normal brightness, in the PWM's full resolution (boot fade). */
void lcd_set_backlight_level(uint8_t level);

/* 0..1 of the normal brightness, in the PWM's full resolution (6400 steps). */
void lcd_set_backlight_fraction(float f);

/* Blend an A8 coverage map, recoloured (0xRRGGBB) at opacity `opa`, onto an
 * RGB565 area in place, with the DMA2D. Blocks until done (a few us for a
 * boot-animation tile). False if the DMA2D refused it: do it in software. */
bool lcd_blend_a8(uint16_t *dst, uint32_t dst_stride_px, const uint8_t *src, uint32_t src_stride, uint32_t w,
                  uint32_t h, uint32_t rgb888, uint8_t opa);

/* Frames shown so far (buffer swaps). */
uint32_t lcd_frame_count(void);

/* Swaps the LTDC did not latch in time (panel stalled), since boot. */
uint32_t lcd_reload_timeouts(void);

#ifdef __cplusplus
}
#endif
