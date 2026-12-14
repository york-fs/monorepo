/**
 * yfs_boot.c - York Formula Student boot sequence for LVGL v9.2+ (800x480, 60 fps).
 *
 * Frame pacing
 *  - The animation state is computed in the display's LV_EVENT_REFR_START, i.e. once per
 *    rendered frame, from the tick at the moment the frame starts. There is no separate
 *    lv_anim/lv_timer clock that could drift out of phase with the refresh, so every frame
 *    shows exactly where things should be at that instant.
 *  - While the boot runs the display refresh timer is set to YFS_BOOT_FRAME_MS (16 ms =
 *    60 fps) whatever LV_DEF_REFR_PERIOD is, and kept running; the old period is restored
 *    when it finishes. Set YFS_BOOT_FRAME_MS to 0 if you drive refreshes yourself from the
 *    LTDC vsync (lv_refr_now() once per vsync) - that is the tear-free gold standard.
 *
 * Fast path (charger monitor, STM32U5 at 160 MHz, LVGL 9.2 without DMA2D): measured on the
 *  board, every lv_draw_image() costs ~65 us of task/decoder/cache overhead whatever the
 *  tile size, and LVGL's software rotation of the needle 13-29 ms a frame, so sweep frames
 *  took 25-80 ms. With LVGL's software renderer and no OS, draw tasks run as they are
 *  created, so once the layer's queue is empty the tiles and the needle are blended
 *  straight into the RGB565 framebuffer here, with LVGL's own RGB565 mix. Any other
 *  layer (e.g. an intermediate one) falls back to the lv_draw_image() path below.
 *
 * Render cost per frame (as designed for an STM32H7)
 *  - Everything is drawn by ONE object's DRAW_MAIN handler from ~1400 small A8 tiles in
 *    flash, recoloured with the logo's ink colours (YORK also has a navy plate tile set, so
 *    the needle passes behind the word exactly as it sits behind it in the logo). A8 + colour is LVGL's cheapest image
 *    path: no decoder, no allocation, no scratch buffer, a single mask blend.
 *  - Only what changed is invalidated, and tightly:
 *      * the light-up front invalidates per radial band of the wedges that changed, so a
 *        moving 30 degree arc costs a thin sliver, not the wedges' bounding boxes;
 *      * the needle invalidates 8 small rectangles along its length (old + new angle),
 *        not its rotated bounding box, so a diagonal needle redraws ~1/5 of the pixels;
 *      * text wipes invalidate their own word only.
 *    The invalid-area count stays well under LV_INV_BUF_SIZE (32), so LVGL never falls
 *    back to a full-screen redraw.
 */
#include "yfs_boot.h"
#include "yfs_boot_assets.h"
#include "src/lvgl_private.h"      /* lv_layer_t::_clip_area, lv_timer_t::period */
#include <math.h>
#include <string.h>

#if LVGL_VERSION_MAJOR != 9 || LVGL_VERSION_MINOR < 2
#error "yfs_boot needs LVGL v9.2 or newer"
#endif

#ifndef YFS_BOOT_FRAME_MS
#define YFS_BOOT_FRAME_MS 16        /* refresh period during the boot. 0 = refresh driven by vsync */
#endif

#define TXT_YORK    0
#define TXT_FORMULA 1
#define TXT_STUDENT 2
#define DEG2RAD     0.01745329252f

typedef struct {
    lv_obj_t *     root;
    lv_obj_t *     art;
    lv_display_t * disp;
    lv_timer_t *   refr_timer;
    uint32_t       refr_period_old;
    uint32_t       start_tick;
    bool           clock_running;
    bool           finished;
    uint8_t        grp_opa[YFS_GROUP_COUNT];
    int16_t        txt_clip[3];     /* revealed width in px */
    int16_t        txt_off[3];      /* x slide offset in px */
    int32_t        needle_rot;      /* needle angle on screen, 0.1 deg, 0..3599 */
    uint8_t        needle_opa;
    uint8_t        bg_mix;
    int16_t        backlight;       /* last level sent, -1 = none yet */
    lv_color_t     ink[YFS_INK_COUNT];
    yfs_boot_done_cb_t done_cb;
    void *         user_data;
} yfs_ctx_t;

static yfs_ctx_t ctx;
static yfs_boot_backlight_cb_t backlight_cb;

static void refr_start_cb(lv_event_t * e);

/* ------------------------------------------------------------------ easing */
static inline float clamp01(float u) { return u < 0.0f ? 0.0f : (u > 1.0f ? 1.0f : u); }
static inline float prog(float t, float a, float b) { return clamp01((t - a) / (b - a)); }
static inline float ease_io_cubic(float u)
{
    if(u < 0.5f) return 4.0f * u * u * u;
    float v = -2.0f * u + 2.0f;
    return 1.0f - v * v * v * 0.5f;
}
/* quintic: zero velocity AND zero acceleration at both ends - no jerk at start or stop */
static inline float smootherstep(float u) { return u * u * u * (u * (u * 6.0f - 15.0f) + 10.0f); }
static inline float smoothstep(float u) { return u * u * (3.0f - 2.0f * u); }
static inline float ease_out_cubic(float u) { float v = 1.0f - u; return 1.0f - v * v * v; }
/* follows v, then brakes smoothly (C1) to a stop at `rest` */
static inline float soft_stop(float v, float rest, float k)
{
    float d = rest - v;
    if(d >= k) return v;
    if(d <= -k) return rest;
    return rest - (d + k) * (d + k) / (4.0f * k);
}
static inline uint8_t to_opa(float f) { return (uint8_t)lroundf(clamp01(f) * 255.0f); }

/* ------------------------------------------------------------------ invalidation helpers */
static void inval_rel(int32_t x1, int32_t y1, int32_t x2, int32_t y2)
{
    lv_area_t c;
    lv_obj_get_coords(ctx.art, &c);
    lv_area_t a = { c.x1 + x1, c.y1 + y1, c.x1 + x2, c.y1 + y2 };
    lv_obj_invalidate_area(ctx.art, &a);
}

static void inval_group_bbox(uint32_t g)
{
    const yfs_group_t * gr = &yfs_groups[g];
    inval_rel(gr->x, gr->y, gr->x + gr->w - 1, gr->y + gr->h - 1);
}

/* screen bbox of needle slice `s` at rotation `rot` (0.1 deg), +2 px for bilinear AA */
static void needle_seg_area(const yfs_needle_seg_t * s, int32_t rot, lv_area_t * out)
{
    float r = rot * 0.1f * DEG2RAD, cs = cosf(r), sn = sinf(r);
    float xs[2] = { (float)s->x0, (float)s->x1 }, ys[2] = { (float)-s->hw, (float)s->hw };
    float minx = 1e9f, maxx = -1e9f, miny = 1e9f, maxy = -1e9f;
    for(int i = 0; i < 2; i++) for(int j = 0; j < 2; j++) {
        float X = xs[i] * cs - ys[j] * sn, Y = xs[i] * sn + ys[j] * cs;
        if(X < minx) minx = X;
        if(X > maxx) maxx = X;
        if(Y < miny) miny = Y;
        if(Y > maxy) maxy = Y;
    }
    out->x1 = YFS_PIVOT_X + (int32_t)floorf(minx) - 2;
    out->y1 = YFS_PIVOT_Y + (int32_t)floorf(miny) - 2;
    out->x2 = YFS_PIVOT_X + (int32_t)ceilf(maxx) + 2;
    out->y2 = YFS_PIVOT_Y + (int32_t)ceilf(maxy) + 2;
}

static void inval_needle(int32_t rot_a, int32_t rot_b)
{
    for(uint32_t i = 0; i < YFS_NEEDLE_SEG_COUNT; i++) {
        lv_area_t a, b;
        needle_seg_area(&yfs_needle_segs[i], rot_a, &a);
        needle_seg_area(&yfs_needle_segs[i], rot_b, &b);
        lv_area_join(&a, &a, &b);
        inval_rel(a.x1, a.y1, a.x2, a.y2);
    }
}

/* ------------------------------------------------------------------ drawing */
static int text_index(uint32_t g)
{
    if(g == YFS_GROUP_YORK) return TXT_YORK;
    if(g == YFS_GROUP_FORMULA) return TXT_FORMULA;
    if(g == YFS_GROUP_STUDENT) return TXT_STUDENT;
    return -1;
}

/* ------------------------------------------------------------------ direct RGB565 drawing */
/* lv_color_16_16_mix(), inlined: same result as LVGL's own blending */
static inline uint16_t mix565(uint16_t fg, uint16_t bg, uint8_t mix)
{
    if(mix >= 255) return fg;
    uint32_t m = ((uint32_t)mix + 4) >> 3;
    uint32_t b = (bg | ((uint32_t)bg << 16)) & 0x7E0F81Fu;
    uint32_t f = (fg | ((uint32_t)fg << 16)) & 0x7E0F81Fu;
    uint32_t r = ((((f - b) * m) >> 5) + b) & 0x7E0F81Fu;
    return (uint16_t)((r >> 16) | r);
}

static inline uint16_t * fb_px(lv_layer_t * layer, int32_t x, int32_t y)
{
    return lv_draw_buf_goto_xy(layer->draw_buf, (uint32_t)(x - layer->buf_area.x1), (uint32_t)(y - layer->buf_area.y1));
}

/* True if this layer can be drawn into directly: RGB565, buffer allocated and everything
 * queued before this object (the backgrounds) already drawn. */
static bool fast_layer(lv_layer_t * layer)
{
    if(layer->color_format != LV_COLOR_FORMAT_RGB565) return false;
    lv_display_t * disp = lv_obj_get_display(ctx.art);
    while(lv_draw_dispatch_layer(disp, layer)) {}
    for(lv_draw_task_t * t = layer->draw_task_head; t; t = t->next)
        if(t->state != LV_DRAW_TASK_STATE_READY) return false;
    return lv_draw_layer_alloc_buf(layer) != NULL;
}

/* A8 image with its top-left at (ax, ay), recoloured, blended within `clip` */
static yfs_boot_blend_a8_cb_t blend_a8_cb;

static void blit_a8(lv_layer_t * layer, const lv_area_t * clip, const lv_image_dsc_t * img,
                    int32_t ax, int32_t ay, lv_color_t color, uint8_t opa)
{
    const uint16_t col = lv_color_to_u16(color);
    const uint32_t stride = img->header.stride;
    const int32_t w = lv_area_get_width(clip);
    /* hardware blender (e.g. DMA2D) for all but the smallest pieces */
    if(blend_a8_cb && w * lv_area_get_height(clip) >= 64 &&
       blend_a8_cb(fb_px(layer, clip->x1, clip->y1), layer->draw_buf->header.stride / 2u,
                   img->data + (uint32_t)(clip->y1 - ay) * stride + (uint32_t)(clip->x1 - ax), stride,
                   (uint32_t)w, (uint32_t)lv_area_get_height(clip),
                   ((uint32_t)color.red << 16) | ((uint32_t)color.green << 8) | color.blue, opa))
        return;
    for(int32_t y = clip->y1; y <= clip->y2; y++) {
        const uint8_t * s = img->data + (uint32_t)(y - ay) * stride + (uint32_t)(clip->x1 - ax);
        uint16_t * d = fb_px(layer, clip->x1, y);
        for(int32_t x = 0; x < w; x++) {
            uint32_t a = s[x];
            if(a == 0) continue;
            if(opa < LV_OPA_MAX) a = LV_OPA_MIX2(a, opa);
            else if(a == 255) { d[x] = col; continue; }
            d[x] = mix565(col, d[x], (uint8_t)a);
        }
    }
}

/* The needle in RAM with a 1 px zero border while the boot runs: a rotated read walks
 * across its rows, and from flash nearly every texel missed the 8 KB ICACHE (measured
 * ~160 cycles per pixel). NULL = not allocated, read from flash. */
static uint8_t * needle_ram;
#define NEEDLE_RAM_STRIDE (YFS_NEEDLE_W + 2)
#define YFS_NEEDLE_W 236
#define YFS_NEEDLE_H 137

static void needle_ram_alloc(void)
{
    if(needle_ram || yfs_needle.header.w != YFS_NEEDLE_W || yfs_needle.header.h != YFS_NEEDLE_H) return;
    needle_ram = lv_malloc_zeroed(NEEDLE_RAM_STRIDE * (YFS_NEEDLE_H + 2));
    if(needle_ram == NULL) return;
    for(uint32_t y = 0; y < YFS_NEEDLE_H; y++)
        memcpy(needle_ram + (y + 1) * NEEDLE_RAM_STRIDE + 1, yfs_needle.data + y * yfs_needle.header.stride, YFS_NEEDLE_W);
}

static void needle_ram_free(void)
{
    lv_free(needle_ram);
    needle_ram = NULL;
}

static inline uint32_t needle_texel(int32_t x, int32_t y)
{
    if((uint32_t)x >= yfs_needle.header.w || (uint32_t)y >= yfs_needle.header.h) return 0;
    return yfs_needle.data[(uint32_t)y * yfs_needle.header.stride + (uint32_t)x];
}

/* steps k >= 0 with lo <= start + k * step <= hi, clipped to [*k0, *k1]; false if none */
static bool step_range(int32_t start, int32_t step, int32_t lo, int32_t hi, int32_t * k0, int32_t * k1)
{
    if(step == 0) return start >= lo && start <= hi;
    int32_t a, b;   /* inclusive range of k */
    if(step > 0) {
        a = start >= lo ? 0 : (lo - start + step - 1) / step;
        if(start > hi) return false;
        b = (hi - start) / step;
    }
    else {
        a = start <= hi ? 0 : (start - hi + (-step) - 1) / (-step);
        if(start < lo) return false;
        b = (start - lo) / (-step);
    }
    if(a > *k0) *k0 = a;
    if(b < *k1) *k1 = b;
    return *k0 <= *k1;
}

/* dx range where lo <= k * dx + b <= hi (ik = 1 / k, or 0 when k is ~0); false if empty */
static inline bool lin_range(float ik, float b, float lo, float hi, float * l, float * r)
{
    if(ik == 0.0f) {
        if(b < lo || b > hi) return false;
        *l = -1e9f;
        *r = 1e9f;
        return true;
    }
    float a0 = (lo - b) * ik, a1 = (hi - b) * ik;
    *l = a0 < a1 ? a0 : a1;
    *r = a0 < a1 ? a1 : a0;
    return true;
}

/* columns of row dy (relative to the pivot) the needle can touch at screen angle (cA, sA):
 * the union of its slices (yfs_needle_segs), grown 2 px for the bilinear fringe.
 * icA = 1 / cA, insA = -1 / sA (0 when the divisor is ~0). */
static bool needle_row_span(float cA, float sA, float icA, float insA, float dy, float * l, float * r)
{
    bool any = false;
    const float b_along = dy * sA, b_across = dy * cA;
    for(uint32_t i = 0; i < YFS_NEEDLE_SEG_COUNT; i++) {
        const yfs_needle_seg_t * s = &yfs_needle_segs[i];
        float l1, r1, l2, r2;
        if(!lin_range(icA, b_along, s->x0 - 2.0f, s->x1 + 2.0f, &l1, &r1)) continue;      /* along */
        if(!lin_range(insA, b_across, -s->hw - 2.0f, s->hw + 2.0f, &l2, &r2)) continue;  /* across */
        if(l2 > l1) l1 = l2;
        if(r2 < r1) r1 = r2;
        if(l1 > r1) continue;
        if(!any || l1 < *l) *l = l1;
        if(!any || r1 > *r) *r = r1;
        any = true;
    }
    return any;
}

/* needle rotated by `rot` (0.1 deg, clockwise) about its pivot, bilinear, within `clip`.
 * `ang` is the needle's screen angle (0.1 deg), for its outline. */
static void blit_needle_rotated(lv_layer_t * layer, const lv_area_t * clip, int32_t pvx, int32_t pvy,
                                int32_t rot, int32_t ang, lv_color_t color, uint8_t opa)
{
    const float ra = ang * 0.1f * DEG2RAD, cA = cosf(ra), sA = sinf(ra);
    const float icA = fabsf(cA) < 1e-6f ? 0.0f : 1.0f / cA, insA = fabsf(sA) < 1e-6f ? 0.0f : -1.0f / sA;
    const float r = rot * 0.1f * DEG2RAD;
    const float cs = cosf(r), sn = sinf(r);
    const int32_t w = yfs_needle.header.w, h = yfs_needle.header.h;

    /* screen bbox of the rotated image, clipped */
    float minx = 1e9f, maxx = -1e9f, miny = 1e9f, maxy = -1e9f;
    for(int i = 0; i < 4; i++) {
        float u = (float)((i & 1) ? w : 0) - YFS_NEEDLE_PIVOT_X;
        float v = (float)((i & 2) ? h : 0) - YFS_NEEDLE_PIVOT_Y;
        float X = u * cs - v * sn, Y = u * sn + v * cs;
        if(X < minx) minx = X;
        if(X > maxx) maxx = X;
        if(Y < miny) miny = Y;
        if(Y > maxy) maxy = Y;
    }
    lv_area_t box = { pvx + (int32_t)floorf(minx) - 1, pvy + (int32_t)floorf(miny) - 1,
                      pvx + (int32_t)ceilf(maxx) + 1, pvy + (int32_t)ceilf(maxy) + 1 };
    if(!lv_area_intersect(&box, &box, clip)) return;

    /* inverse map, 16.16 fixed point: image = pivot + R(-rot) * (screen - pivot) */
    const int32_t du = (int32_t)lroundf(cs * 65536.0f), dv = (int32_t)lroundf(-sn * 65536.0f);
    const uint16_t col = lv_color_to_u16(color);
    for(int32_t y = box.y1; y <= box.y2; y++) {
        const float dy = (float)(y - pvy);
        float sl, sr;
        if(!needle_row_span(cA, sA, icA, insA, dy, &sl, &sr)) continue;
        int32_t xa = pvx + (int32_t)floorf(sl), xb = pvx + (int32_t)ceilf(sr);
        if(xa < box.x1) xa = box.x1;
        if(xb > box.x2) xb = box.x2;
        if(xa > xb) continue;
        const float dx = (float)(xa - pvx);
        int32_t u = (int32_t)lroundf((cs * dx + sn * dy + YFS_NEEDLE_PIVOT_X) * 65536.0f);
        int32_t v = (int32_t)lroundf((-sn * dx + cs * dy + YFS_NEEDLE_PIVOT_Y) * 65536.0f);
        uint16_t * d = fb_px(layer, xa, y);
        const uint8_t * base = needle_ram ? needle_ram + NEEDLE_RAM_STRIDE + 1 : NULL;   /* texel (0, 0) */
        if(base) {
            /* only the columns whose sample lies on the (bordered) image: no per-pixel checks */
            int32_t k0 = 0, k1 = xb - xa;
            if(!step_range(u, du, -65536, w * 65536 - 1, &k0, &k1)) continue;
            if(!step_range(v, dv, -65536, h * 65536 - 1, &k0, &k1)) continue;
            u += du * k0;
            v += dv * k0;
            d += k0;
            for(int32_t k = k0; k <= k1; k++, d++, u += du, v += dv) {
                const uint32_t fx = (u >> 8) & 0xFF, fy = (v >> 8) & 0xFF;
                const uint8_t * q = base + (v >> 16) * NEEDLE_RAM_STRIDE + (u >> 16);
                const uint32_t t0 = q[0] * (256 - fx) + q[1] * fx;
                const uint32_t t1 = q[NEEDLE_RAM_STRIDE] * (256 - fx) + q[NEEDLE_RAM_STRIDE + 1] * fx;
                uint32_t a = (t0 * (256 - fy) + t1 * fy) >> 16;
                if(a == 0) continue;
                if(opa < LV_OPA_MAX) a = LV_OPA_MIX2(a, opa);
                else if(a >= 255) { *d = col; continue; }
                *d = mix565(col, *d, (uint8_t)a);
            }
            continue;
        }
        for(int32_t x = xa; x <= xb; x++, d++, u += du, v += dv) {
            const int32_t x0 = u >> 16, y0 = v >> 16;
            if(x0 < -1 || x0 >= w || y0 < -1 || y0 >= h) continue;
            const uint32_t fx = (u >> 8) & 0xFF, fy = (v >> 8) & 0xFF;
            uint32_t t0, t1;
            if(base) {
                const uint8_t * q = base + y0 * NEEDLE_RAM_STRIDE + x0;   /* border: never out of range */
                t0 = q[0] * (256 - fx) + q[1] * fx;
                t1 = q[NEEDLE_RAM_STRIDE] * (256 - fx) + q[NEEDLE_RAM_STRIDE + 1] * fx;
            }
            else {
                t0 = needle_texel(x0, y0) * (256 - fx) + needle_texel(x0 + 1, y0) * fx;
                t1 = needle_texel(x0, y0 + 1) * (256 - fx) + needle_texel(x0 + 1, y0 + 1) * fx;
            }
            uint32_t a = (t0 * (256 - fy) + t1 * fy) >> 16;
            if(a == 0) continue;
            if(opa < LV_OPA_MAX) a = LV_OPA_MIX2(a, opa);
            else if(a >= 255) { *d = col; continue; }
            *d = mix565(col, *d, (uint8_t)a);
        }
    }
}

/* yfs_pieces is generated in group order: index each group's run once */
static uint16_t grp_first[YFS_GROUP_COUNT], grp_count[YFS_GROUP_COUNT];
static bool grp_indexed;

static void index_groups(void)
{
    if(grp_indexed) return;
    memset(grp_count, 0, sizeof(grp_count));
    for(uint32_t i = 0; i < YFS_PIECE_COUNT; i++) {
        uint32_t g = yfs_pieces[i].group;
        if(grp_count[g] == 0) grp_first[g] = (uint16_t)i;
        else if(grp_first[g] + grp_count[g] != i) return;   /* not contiguous: keep scanning all */
        grp_count[g]++;
    }
    grp_indexed = true;
}

/* draw the tiles of either the dial/red tick (text == false) or the three words */
static void draw_pieces(lv_layer_t * layer, const lv_area_t * c, const lv_area_t * clip_orig, bool text, bool fast)
{
    lv_draw_image_dsc_t d;
    lv_draw_image_dsc_init(&d);
    d.recolor_opa = LV_OPA_COVER;

    /* groups that are visible and overlap this area; text never leaves its group's box */
    bool vis[YFS_GROUP_COUNT];
    for(uint32_t g = 0; g < YFS_GROUP_COUNT; g++) {
        const yfs_group_t * gr = &yfs_groups[g];
        lv_area_t ga = { c->x1 + gr->x, c->y1 + gr->y, c->x1 + gr->x + gr->w - 1, c->y1 + gr->y + gr->h - 1 };
        vis[g] = (text_index(g) >= 0) == text && ctx.grp_opa[g] > LV_OPA_MIN && lv_area_is_on(&ga, clip_orig);
    }

    uint32_t g = 0, i = 0, end = 0;
    for(;; i++) {
        /* walk the visible groups' runs, or every piece if there is no index */
        if(grp_indexed) {
            while(i >= end && g < YFS_GROUP_COUNT) {
                if(vis[g]) {
                    i = grp_first[g];
                    end = i + grp_count[g];
                }
                g++;
            }
            if(i >= end) break;
        }
        else if(i >= YFS_PIECE_COUNT) break;
        const yfs_piece_t * p = &yfs_pieces[i];
        if(!vis[p->group]) continue;
        int ti = text_index(p->group);
        uint8_t opa = ctx.grp_opa[p->group];

        int32_t off = 0;
        lv_area_t clip = *clip_orig;
        if(ti >= 0) {
            /* text wipe: clip to the revealed part of the word, slide the art in */
            const yfs_group_t * g = &yfs_groups[p->group];
            lv_area_t wipe = { c->x1 + g->x, c->y1 + g->y, c->x1 + g->x + ctx.txt_clip[ti] - 1, c->y1 + g->y + g->h - 1 };
            if(ctx.txt_clip[ti] <= 0 || !lv_area_intersect(&clip, &clip, &wipe)) continue;
            off = ctx.txt_off[ti];
        }

        lv_area_t a = { c->x1 + p->x + off, c->y1 + p->y, c->x1 + p->x + off + p->img.header.w - 1,
                        c->y1 + p->y + p->img.header.h - 1 };
        if(!lv_area_intersect(&clip, &clip, &a)) continue;   /* the common case: skip quickly */

        if(fast) {
            blit_a8(layer, &clip, &p->img, a.x1, a.y1, ctx.ink[p->ink], opa);
            continue;
        }
        d.src = &p->img;
        d.opa = opa;
        d.recolor = ctx.ink[p->ink];
        layer->_clip_area = clip;
        lv_draw_image(layer, &d, &a);
    }
    layer->_clip_area = *clip_orig;
}

static void art_draw_cb(lv_event_t * e)
{
    lv_layer_t * layer = lv_event_get_layer(e);
    const lv_area_t clip_orig = layer->_clip_area;
    lv_area_t c;
    lv_obj_get_coords(ctx.art, &c);

    const bool fast = fast_layer(layer);

    /* same stacking as the logo: dial + red tick, then the needle, then the words */
    draw_pieces(layer, &c, &clip_orig, false, fast);

    /* needle: A8 recoloured red, rotated about its hub by the software transform.
     * Only the parts inside the (tight) dirty areas are actually transformed. */
    if(ctx.needle_opa > LV_OPA_MIN) {
        lv_draw_image_dsc_t n;
        lv_draw_image_dsc_init(&n);
        n.src = &yfs_needle;
        n.opa = ctx.needle_opa;
        n.recolor = lv_color_hex(YFS_NEEDLE_COLOR);
        n.recolor_opa = LV_OPA_COVER;
        int32_t r = ctx.needle_rot - YFS_NEEDLE_REST_X10;   /* image is stored at its logo angle */
        if(r < 0) r += 3600;
        n.rotation = r;                     /* exactly 0 at rest: no transform, pixel exact */
        n.pivot.x = YFS_NEEDLE_PIVOT_X;
        n.pivot.y = YFS_NEEDLE_PIVOT_Y;
        n.antialias = 1;
        lv_area_t na = { c.x1 + YFS_PIVOT_X - YFS_NEEDLE_PIVOT_X, c.y1 + YFS_PIVOT_Y - YFS_NEEDLE_PIVOT_Y, 0, 0 };
        na.x2 = na.x1 + yfs_needle.header.w - 1;
        na.y2 = na.y1 + yfs_needle.header.h - 1;
        lv_area_t nclip;
        if(!fast) lv_draw_image(layer, &n, &na);
        else if(r != 0) blit_needle_rotated(layer, &clip_orig, c.x1 + YFS_PIVOT_X, c.y1 + YFS_PIVOT_Y, r, ctx.needle_rot, n.recolor, n.opa);
        else if(lv_area_intersect(&nclip, &na, &clip_orig)) blit_a8(layer, &nclip, &yfs_needle, na.x1, na.y1, n.recolor, n.opa);
    }

    draw_pieces(layer, &c, &clip_orig, true, fast);
}

/* ------------------------------------------------------------------ timeline */
static void set_text(int ti, uint32_t g, float k0, float k1, float slide, float t)
{
    float e = ease_out_cubic(prog(t, k0, k1));
    int16_t clip = (int16_t)lroundf(yfs_groups[g].w * e);
    int16_t off = (int16_t)lroundf(-slide * (1.0f - e));
    if(clip == ctx.txt_clip[ti] && off == ctx.txt_off[ti]) return;
    ctx.txt_clip[ti] = clip;
    ctx.txt_off[ti] = off;
    ctx.grp_opa[g] = clip > 0 ? LV_OPA_COVER : LV_OPA_TRANSP;
    inval_group_bbox(g);
}

static void update(float t)
{
    /* black -> navy: either a backlight ramp (perfectly smooth) or a colour fade */
    float bgf = ease_io_cubic(prog(t, YFS_T_BG_IN0, YFS_T_BG_IN1));
    if(backlight_cb) {
        int16_t lvl = (int16_t)lroundf(255.0f * powf(bgf, 2.2f));   /* perceptually even */
        if(lvl != ctx.backlight) {
            ctx.backlight = lvl;
            backlight_cb((uint8_t)lvl);
        }
    }
    else {
        uint8_t mix = to_opa(bgf);
        if(mix != ctx.bg_mix) {
            ctx.bg_mix = mix;
            lv_obj_set_style_bg_color(ctx.root, lv_color_mix(lv_color_hex(YFS_BG_COLOR), lv_color_black(), mix), 0);
        }
    }

    /* one smooth full-circle sweep drives the light-up front; the needle rides it and
     * brakes to a stop back at its logo position after one full turn */
    float v = YFS_T_A_ZERO + (YFS_T_TRAIL_END - YFS_T_A_ZERO) * smootherstep(prog(t, YFS_T_SWEEP0, YFS_T_SWEEP1));
    float a = soft_stop(v, YFS_T_A_END, YFS_T_STOP_K);
    int32_t rot = (int32_t)lroundf(a * 10.0f) % 3600;
    if(rot < 0) rot += 3600;
    uint8_t nopa = to_opa(ease_io_cubic(prog(t, YFS_T_NEEDLE_IN0, YFS_T_NEEDLE_IN1)));
    if(rot != ctx.needle_rot || nopa != ctx.needle_opa) {
        if(nopa > LV_OPA_MIN || ctx.needle_opa > LV_OPA_MIN) inval_needle(ctx.needle_rot, rot);
        ctx.needle_rot = rot;
        ctx.needle_opa = nopa;
    }

    /* dial light-up: each 5 degree wedge fades in behind the front. Changed wedges are
     * merged per radial band so the dirty areas hug the moving arc. */
    float rv = (t >= YFS_T_SWEEP0) ? v : YFS_T_A_ZERO - 40.0f;
    lv_area_t band[YFS_BIN_COUNT];
    bool band_used[YFS_BIN_COUNT] = { false };
    for(uint32_t g = 0; g < YFS_GROUP_COUNT; g++) {
        const yfs_group_t * gr = &yfs_groups[g];
        if(gr->kind != YFS_KIND_WEDGE) continue;
        float a0 = gr->a0_x10 * 0.1f;
        if(a0 < YFS_T_A_WRAP) a0 += 360.0f;
        uint8_t opa = to_opa(smoothstep(clamp01((rv - a0) / YFS_T_FADE_DEG)));
        if(opa == ctx.grp_opa[g]) continue;
        ctx.grp_opa[g] = opa;
        for(uint32_t r = gr->rect_first; r < (uint32_t)gr->rect_first + gr->rect_count; r++) {
            const yfs_rect_t * rc = &yfs_rects[r];
            lv_area_t ar = { rc->x, rc->y, rc->x + rc->w - 1, rc->y + rc->h - 1 };
            if(band_used[rc->bin]) lv_area_join(&band[rc->bin], &band[rc->bin], &ar);
            else { band[rc->bin] = ar; band_used[rc->bin] = true; }
        }
    }
    for(uint32_t b = 0; b < YFS_BIN_COUNT; b++)
        if(band_used[b]) inval_rel(band[b].x1, band[b].y1, band[b].x2, band[b].y2);

    /* redline tick flashes as the light front passes it */
    uint8_t ropa;
    if(t < YFS_T_FLASH0) ropa = LV_OPA_TRANSP;
    else if(t < YFS_T_FLASH1) ropa = (((int32_t)((t - YFS_T_FLASH0) / YFS_T_FLASH_MS)) & 1) ? 64 : LV_OPA_COVER;
    else ropa = LV_OPA_COVER;
    if(ropa != ctx.grp_opa[YFS_GROUP_REDMARK]) {
        ctx.grp_opa[YFS_GROUP_REDMARK] = ropa;
        inval_group_bbox(YFS_GROUP_REDMARK);
    }

    set_text(TXT_YORK, YFS_GROUP_YORK, YFS_T_YORK0, YFS_T_YORK1, YFS_T_SLIDE_YORK, t);
    set_text(TXT_FORMULA, YFS_GROUP_FORMULA, YFS_T_FORMULA0, YFS_T_FORMULA1, YFS_T_SLIDE_FORMULA, t);
    set_text(TXT_STUDENT, YFS_GROUP_STUDENT, YFS_T_STUDENT0, YFS_T_STUDENT1, YFS_T_SLIDE_STUDENT, t);
}

/* ------------------------------------------------------------------ frame clock */
static void release_display(void)
{
    if(ctx.disp) lv_display_remove_event_cb_with_user_data(ctx.disp, refr_start_cb, &ctx);
    if(ctx.refr_timer && YFS_BOOT_FRAME_MS > 0) lv_timer_set_period(ctx.refr_timer, ctx.refr_period_old);
    ctx.disp = NULL;
    ctx.refr_timer = NULL;
}

static void finish_async(void * user)
{
    LV_UNUSED(user);
    release_display();
    needle_ram_free();   /* the needle is at rest now: drawn unrotated from flash */
    if(ctx.done_cb) ctx.done_cb(ctx.user_data);
}

static void refr_start_cb(lv_event_t * e)
{
    LV_UNUSED(e);
    if(ctx.root == NULL || ctx.finished) return;

    /* the clock starts on the first rendered frame, so slow init can't eat the intro */
    uint32_t now = lv_tick_get();
    if(!ctx.clock_running) {
        ctx.clock_running = true;
        ctx.start_tick = now;
    }
    float t = (float)lv_tick_elaps(ctx.start_tick);
    if(t >= YFS_T_END) {
        t = YFS_T_END;
        ctx.finished = true;
    }
    update(t);

    if(ctx.finished) {
        lv_async_call(finish_async, NULL);        /* never tear down inside the refresh */
    }
    else if(YFS_BOOT_FRAME_MS > 0 && ctx.refr_timer) {
        lv_timer_resume(ctx.refr_timer);          /* keep frames coming even on still frames */
    }
}

static void root_delete_cb(lv_event_t * e)
{
    LV_UNUSED(e);
    lv_async_call_cancel(finish_async, NULL);
    release_display();
    needle_ram_free();
    ctx.root = NULL;            /* parent screen was deleted under us */
}

/* ------------------------------------------------------------------ public API */
void yfs_boot_set_blend_a8_cb(yfs_boot_blend_a8_cb_t cb)
{
    blend_a8_cb = cb;
}

void yfs_boot_set_backlight_cb(yfs_boot_backlight_cb_t cb)
{
    backlight_cb = cb;
}

lv_obj_t * yfs_boot_start(lv_obj_t * parent, yfs_boot_done_cb_t done_cb, void * user_data)
{
    yfs_boot_delete();
    index_groups();
    needle_ram_alloc();
    memset(&ctx, 0, sizeof(ctx));
    ctx.done_cb = done_cb;
    ctx.user_data = user_data;
    ctx.needle_rot = 0;
    ctx.backlight = -1;
    static const uint32_t inks[YFS_INK_COUNT] = YFS_INK_COLORS;
    for(int i = 0; i < YFS_INK_COUNT; i++) ctx.ink[i] = lv_color_hex(inks[i]);

    ctx.root = lv_obj_create(parent);
    lv_obj_remove_style_all(ctx.root);
    lv_obj_set_size(ctx.root, YFS_HOR_RES, YFS_VER_RES);
    lv_obj_center(ctx.root);
    lv_obj_set_style_bg_opa(ctx.root, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(ctx.root, backlight_cb ? lv_color_hex(YFS_BG_COLOR) : lv_color_black(), 0);
    lv_obj_remove_flag(ctx.root, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(ctx.root, root_delete_cb, LV_EVENT_DELETE, NULL);

    ctx.art = lv_obj_create(ctx.root);
    lv_obj_remove_style_all(ctx.art);
    lv_obj_set_size(ctx.art, YFS_HOR_RES, YFS_VER_RES);
    lv_obj_remove_flag(ctx.art, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(ctx.art, art_draw_cb, LV_EVENT_DRAW_MAIN, NULL);

    update(0.0f);

    ctx.disp = lv_obj_get_display(ctx.root);
    lv_display_add_event_cb(ctx.disp, refr_start_cb, LV_EVENT_REFR_START, &ctx);
    ctx.refr_timer = lv_display_get_refr_timer(ctx.disp);
    if(ctx.refr_timer && YFS_BOOT_FRAME_MS > 0) {
        ctx.refr_period_old = ctx.refr_timer->period;
        lv_timer_set_period(ctx.refr_timer, YFS_BOOT_FRAME_MS);
        lv_timer_resume(ctx.refr_timer);
    }
    return ctx.root;
}

void yfs_boot_skip(void)
{
    if(ctx.root == NULL || ctx.finished) return;
    ctx.clock_running = true;
    ctx.start_tick = lv_tick_get() - (uint32_t)YFS_T_END;   /* next frame is the final one */
    lv_obj_invalidate(ctx.root);
}

void yfs_boot_delete(void)
{
    if(ctx.root == NULL) return;
    lv_obj_delete(ctx.root);   /* root_delete_cb releases the display hooks */
}
