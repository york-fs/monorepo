/**
 * yfs_boot.h - York Formula Student boot sequence for LVGL v9.2+ (800x480, 60 fps).
 *
 *   black -> navy fade; the needle fades in at its logo position, makes one full 360 degree
 *   turn lighting the dial up behind it and eases back into place; YORK launches as the
 *   needle passes it, the redline tick flashes, then FORMULA / STUDENT wipe in.
 *   The last frame is the logo.
 *
 * Usage:
 *   static void boot_done(void * user) { lv_screen_load(main_screen); }
 *   ...
 *   yfs_boot_set_backlight_cb(board_set_backlight);   // optional, see below
 *   yfs_boot_start(lv_screen_active(), boot_done, NULL);
 */
#ifndef YFS_BOOT_H
#define YFS_BOOT_H

#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*yfs_boot_done_cb_t)(void * user_data);
typedef void (*yfs_boot_backlight_cb_t)(uint8_t level);   /* 0 = off, 255 = full */

/**
 * Optional. In RGB565 a black -> navy colour fade only has ~11 distinct shades, so it
 * steps visibly. If you give a backlight setter (e.g. a PWM duty), the screen is navy from
 * the start and the fade is done with the backlight instead: perfectly smooth.
 * Call before yfs_boot_start(). The backlight is left at 255.
 */
void yfs_boot_set_backlight_cb(yfs_boot_backlight_cb_t cb);

/**
 * Optional. Blend an A8 coverage map, recoloured with `rgb888` at opacity `opa`, onto an
 * RGB565 area in place (strides in pixels for dst, bytes for src), e.g. with the STM32
 * DMA2D. Return false to have it done in software. Used for the dial and text tiles.
 */
typedef bool (*yfs_boot_blend_a8_cb_t)(uint16_t * dst, uint32_t dst_stride_px, const uint8_t * src,
                                       uint32_t src_stride, uint32_t w, uint32_t h, uint32_t rgb888, uint8_t opa);
void yfs_boot_set_blend_a8_cb(yfs_boot_blend_a8_cb_t cb);

/**
 * Build the boot screen on `parent` (normally lv_screen_active()) and start it.
 * `done_cb` (may be NULL) is called once when the logo has settled (~3.6 s after the
 * first frame). The objects are left on screen; delete them with yfs_boot_delete() or by
 * loading another screen with auto_del.
 * Returns the root object.
 */
lv_obj_t * yfs_boot_start(lv_obj_t * parent, yfs_boot_done_cb_t done_cb, void * user_data);

/** Jump straight to the final logo frame (e.g. if the user presses a button). */
void yfs_boot_skip(void);

/** Stop the animation and delete the boot objects. */
void yfs_boot_delete(void);

#ifdef __cplusplus
}
#endif

#endif /* YFS_BOOT_H */
