#include "ui_common.hh"

#include <cstdio>
#include <cstring>

lv_obj_t *ui_box(lv_obj_t *parent, int x, int y, int w, int h, uint32_t bg) {
    lv_obj_t *o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, w, h);
    lv_obj_set_style_bg_color(o, lv_color_hex(bg), 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_SCROLLABLE);
    return o;
}

lv_obj_t *ui_label(lv_obj_t *parent, int x, int y, const lv_font_t *font, uint32_t color, const char *text) {
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_set_pos(l, x, y);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
    lv_label_set_text(l, text);
    return l;
}

lv_obj_t *ui_card(lv_obj_t *parent, int x, int y, int w, int h, const char *title, lv_obj_t **tag) {
    lv_obj_t *c = ui_box(parent, x, y, w, h, C_CARD);
    lv_obj_set_style_radius(c, 8, 0);
    ui_set_border(c, C_BORDER, 1);
    ui_label(c, 16, 12, &lv_font_montserrat_16, C_MUTED, title);
    if (tag) {
        *tag = ui_label(c, 0, 12, &lv_font_montserrat_16, C_STALE, "");
        lv_obj_align(*tag, LV_ALIGN_TOP_RIGHT, -16, 12);
    }
    return c;
}

void ui_set_color(lv_obj_t *o, uint32_t c) {
    lv_obj_set_style_text_color(o, lv_color_hex(c), 0);
}

void ui_set_text(lv_obj_t *o, const char *t) {
    if (std::strcmp(lv_label_get_text(o), t) != 0)
        lv_label_set_text(o, t);
}

void ui_set_border(lv_obj_t *o, uint32_t c, int width) {
    lv_obj_set_style_border_color(o, lv_color_hex(c), 0);
    lv_obj_set_style_border_width(o, width, 0);
}

void ui_set_focus(lv_obj_t *o, bool focused) {
    lv_obj_set_style_outline_color(o, lv_color_hex(C_BLUE), 0);
    lv_obj_set_style_outline_width(o, focused ? 3 : 0, 0);
    lv_obj_set_style_outline_pad(o, 1, 0);
}

void ui_show(lv_obj_t *o, bool on) {
    if (on)
        lv_obj_remove_flag(o, LV_OBJ_FLAG_HIDDEN);
    else
        lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
}

void ui_fmt_fault(char *b, size_t n, uint16_t flags, const char *(*name)(unsigned)) {
    if (!flags)
        return;
    const char *first = name(static_cast<unsigned>(__builtin_ctz(flags)));
    const int more = __builtin_popcount(flags) - 1;
    if (more)
        std::snprintf(b, n, "FAULT: %s +%d", first, more);
    else
        std::snprintf(b, n, "FAULT: %s", first);
}

void ui_fmt_age(char *b, size_t n, uint32_t age_ms) {
    const uint32_t s = age_ms / 1000u;
    if (s < 60u)
        std::snprintf(b, n, "%lu s", static_cast<unsigned long>(s));
    else if (s < 3600u)
        std::snprintf(b, n, "%lum", static_cast<unsigned long>(s / 60u));
    else if (s < 100u * 3600u)
        std::snprintf(b, n, "%luh", static_cast<unsigned long>(s / 3600u));
    else
        std::snprintf(b, n, "%lud", static_cast<unsigned long>(s / 86400u));
}

bool ui_quality_tag(lv_obj_t *tag, const cm_rx_t *rx, uint32_t now, uint32_t timeout) {
    char b[24], age[12];
    switch (cm_quality(rx, now, timeout)) {
    case CM_Q_FRESH:
        ui_set_text(tag, "");
        return true;
    case CM_Q_STALE:
        ui_fmt_age(age, sizeof(age), cm_age_ms(rx, now));
        std::snprintf(b, sizeof(b), "STALE %s", age);
        ui_set_text(tag, b);
        ui_set_color(tag, C_STALE);
        return false;
    default:
        ui_set_text(tag, "NO DATA");
        ui_set_color(tag, C_STALE);
        return false;
    }
}

void ui_fmt_mv(char *b, size_t n, uint16_t mv) {
    std::snprintf(b, n, "%u.%03u V", mv / 1000u, mv % 1000u);
}

void ui_fmt_ma(char *b, size_t n, int32_t ma) {
    const uint32_t a = ma < 0 ? 0u - static_cast<uint32_t>(ma) : static_cast<uint32_t>(ma);
    std::snprintf(b, n, "%s%lu.%lu A", ma < 0 ? "-" : "", static_cast<unsigned long>(a / 1000u),
                  static_cast<unsigned long>(a % 1000u / 100u));
}
