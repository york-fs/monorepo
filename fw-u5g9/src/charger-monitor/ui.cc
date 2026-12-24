/*
 * LCD user interface: header shared by every page (status bar + BMS fault
 * banner, always in the same place), page bodies, navigation and the Mark toast.
 *
 * Controls (CLAUDE.md stage 2):
 *   left knob turn   change page (Overview, Pack, Diagnostics, Settings)
 *   left knob press  go to Overview
 *   right knob turn  move the selection; in Segment detail, flip Side A/B
 *   right knob press open the selected segment's detail
 *   Button 1 (Back)  leave details
 *   Button 2 (Mark)  held 0.5 s: timestamped MARK event in the session log
 */
#include "ui.hh"

#include <cstdio>
#include <iterator>

#include "cm_derived.h"
#include "cm_pack.h"
#include "logger.hh"
#include "ui_pages.hh"

namespace {
enum Page : unsigned { PageOverview, PagePack, PageDiag, PageSettings, PageSegment, PageCount };

/* Pages the left knob steps through, in order. Segment detail is a sub-page of Pack. */
constexpr Page k_ring[] = {PageOverview, PagePack, PageDiag, PageSettings};
constexpr auto k_ring_len = static_cast<unsigned>(std::size(k_ring));

struct Field {
    lv_obj_t *caption;
    lv_obj_t *value;
};

Field s_charge{};
Field s_bms{};
Field s_can{};
lv_obj_t *s_chg_dot = nullptr;
lv_obj_t *s_chg_value = nullptr;
lv_obj_t *s_rec = nullptr; /* top right: Elcon charger + REC tag */
lv_obj_t *s_banner = nullptr;
lv_obj_t *s_banner_text = nullptr;
lv_obj_t *s_body[PageCount]{};
lv_obj_t *s_toast = nullptr;
lv_obj_t *s_toast_text = nullptr;
uint32_t s_toast_until = 0;

Page s_page = PageOverview;
lv_obj_t *s_screen = nullptr;
unsigned s_selected = 0; /* segment slot, 0 = A */
unsigned s_side = 0;     /* 0 = Side A, 1 = Side B */

/* Header columns, from the measured widths of the longest texts (montserrat
 * 16 caption / 20 value): Charge "Last: Complete, 59m ago" 201 px, BMS
 * "STALE 59m" 113, CAN "CAN 1000 kbit/s" 129, Charger "FAULT: Input voltage
 * fault +2" 292. Each label is clipped with "..." at its column width. */
void field(lv_obj_t *bar, int x, int w, Field *f, const char *caption) {
    f->caption = ui_label(bar, x, 8, &lv_font_montserrat_16, C_MUTED, caption);
    f->value = ui_label(bar, x, 30, &lv_font_montserrat_20, C_TEXT, "--");
    lv_obj_set_width(f->caption, w);
    lv_obj_set_width(f->value, w);
    lv_label_set_long_mode(f->caption, LV_LABEL_LONG_DOT);
    lv_label_set_long_mode(f->value, LV_LABEL_LONG_DOT);
}

void show_page(Page p) {
    if (p == s_page)
        return;
    if (s_page == PageSettings)
        ui_settings_on_leave(); /* never come back to an armed Format question */
    if (p == PageDiag || s_page == PageDiag)
        ui_diag_reset_scroll();
    lv_obj_add_flag(s_body[s_page], LV_OBJ_FLAG_HIDDEN);
    lv_obj_remove_flag(s_body[p], LV_OBJ_FLAG_HIDDEN);
    s_page = p;
}

void toast(const char *text, uint32_t now) {
    ui_set_text(s_toast_text, text);
    lv_obj_center(s_toast_text);
    lv_obj_remove_flag(s_toast, LV_OBJ_FLAG_HIDDEN);
    s_toast_until = now + 3000u;
}

/* ---- header ------------------------------------------------------------- */
/* Elcon charger: its 1 s status frame is the heartbeat. Green dot = online,
 * hollow grey = offline or never seen, red = the charger reports a fault. */
void update_charger(const cm_model_t *m, uint32_t now) {
    char b[64], age[12];
    const cm_quality_t q = cm_quality(&m->elcon_rx, now, CM_TIMEOUT_ELCON_MS);
    const uint8_t faults = m->elcon_flags & CM_ELCON_FAULT_MASK;
    uint32_t dot = C_CARD, ring = C_STALE, ink = C_STALE;

    if (q == CM_Q_MISSING) {
        std::snprintf(b, sizeof(b), "Not seen");
    } else if (q == CM_Q_STALE) {
        ui_fmt_age(age, sizeof(age), cm_age_ms(&m->elcon_rx, now));
        std::snprintf(b, sizeof(b), "Offline, %s ago", age);
    } else if (faults) {
        unsigned first = 0, n = 0;
        for (unsigned i = CM_EF_COUNT; i-- > 0;)
            if (faults & (1u << i)) {
                first = i;
                n++;
            }
        if (n > 1)
            std::snprintf(b, sizeof(b), "FAULT: %s +%u", cm_elcon_flag_name(first), n - 1);
        else
            std::snprintf(b, sizeof(b), "FAULT: %s", cm_elcon_flag_name(first));
        dot = ring = ink = C_RED;
    } else {
        std::snprintf(b, sizeof(b), "Online  %u.%u V  %u.%u A", m->elcon_out_dv / 10u, m->elcon_out_dv % 10u,
                      m->elcon_out_da / 10u, m->elcon_out_da % 10u);
        dot = ring = C_GREEN;
        ink = C_TEXT;
    }
    lv_obj_set_style_bg_color(s_chg_dot, lv_color_hex(dot), 0);
    ui_set_border(s_chg_dot, ring, 2);
    ui_set_text(s_chg_value, b);
    ui_set_color(s_chg_value, ink);
}

void update_header(const cm_model_t *m, uint32_t now, const ui_status_t *st) {
    char b[200], list[160], age[12];

    switch (cm_quality(&m->bms_charge_rx, now, CM_TIMEOUT_CHARGE_MS)) {
    case CM_Q_FRESH:
        ui_set_text(s_charge.caption, "Charge state");
        ui_set_text(s_charge.value, cm_charge_state_name(m->charge_state));
        ui_set_color(s_charge.value, C_TEXT);
        break;
    case CM_Q_STALE:
        ui_fmt_age(age, sizeof(age), cm_age_ms(&m->bms_charge_rx, now));
        std::snprintf(b, sizeof(b), "Last: %s, %s ago", cm_charge_state_name(m->charge_state), age);
        ui_set_text(s_charge.caption, b);
        ui_set_text(s_charge.value, "No charge status");
        ui_set_color(s_charge.value, C_STALE);
        break;
    default:
        ui_set_text(s_charge.caption, "Charge state");
        ui_set_text(s_charge.value, "No charge status");
        ui_set_color(s_charge.value, C_STALE);
        break;
    }

    const cm_quality_t sq = cm_quality(&m->bms_status_rx, now, CM_TIMEOUT_FAST_MS);
    if (sq == CM_Q_STALE) {
        ui_fmt_age(age, sizeof(age), cm_age_ms(&m->bms_status_rx, now));
        std::snprintf(b, sizeof(b), "STALE %s", age);
    }
    ui_set_text(s_bms.value, sq == CM_Q_FRESH ? "Receiving" : sq == CM_Q_STALE ? b : "No data");
    ui_set_color(s_bms.value, sq == CM_Q_FRESH ? C_TEXT : C_STALE);

    if (st->replay_active) {
        ui_set_text(s_can.caption, "CAN (PC replay)");
        ui_set_text(s_can.value, "REPLAY");
        ui_set_color(s_can.value, C_AMBER);
    } else {
        std::snprintf(b, sizeof(b), "CAN %lu kbit/s", static_cast<unsigned long>(st->can_bitrate / 1000u));
        ui_set_text(s_can.caption, b);
        if (!st->can_running) {
            ui_set_text(s_can.value, "CAN fault");
            ui_set_color(s_can.value, C_AMBER);
        } else if (st->can_bus_off || st->can_error_passive) {
            ui_set_text(s_can.value, st->can_bus_off ? "Bus off" : "Bus errors");
            ui_set_color(s_can.value, C_AMBER);
        } else {
            ui_set_text(s_can.value, st->can_receiving ? "Receiving" : "No traffic");
            ui_set_color(s_can.value, st->can_receiving ? C_TEXT : C_STALE);
        }
    }

    update_charger(m, now);

    const log_status_t *ls = logger_status();
    switch (ls->state) {
    case LOG_RECORDING:
        std::snprintf(b, sizeof(b), "REC S%04lu", static_cast<unsigned long>(ls->session));
        ui_set_text(s_rec, b);
        ui_set_color(s_rec, C_TEXT);
        break;
    case LOG_WAITING:
        ui_set_text(s_rec, "Not recording");
        ui_set_color(s_rec, C_MUTED);
        break;
    case LOG_FORMATTING:
        ui_set_text(s_rec, "Formatting");
        ui_set_color(s_rec, C_AMBER);
        break;
    case LOG_CARD_ERROR:
        ui_set_text(s_rec, "SD error");
        ui_set_color(s_rec, C_AMBER);
        break;
    case LOG_CARD_FULL:
        ui_set_text(s_rec, "SD card full");
        ui_set_color(s_rec, C_AMBER);
        break;
    default:
        ui_set_text(s_rec, "No SD card");
        ui_set_color(s_rec, C_STALE);
        break;
    }

    /* Banner: BMS fault flags; "No BMS faults reported" only while status is fresh. */
    if (sq != CM_Q_FRESH) {
        lv_obj_set_style_bg_color(s_banner, lv_color_hex(C_UNKNOWN), 0);
        ui_set_color(s_banner_text, C_TEXT);
        ui_set_text(s_banner_text, sq == CM_Q_MISSING ? "No BMS status received - fault state unknown"
                                                      : "BMS status STALE - fault state unknown");
    } else if (cm_fault_text(m, now, list, sizeof(list)) > 0) {
        lv_obj_set_style_bg_color(s_banner, lv_color_hex(C_RED), 0);
        ui_set_color(s_banner_text, 0xFFFFFF);
        std::snprintf(b, sizeof(b), LV_SYMBOL_WARNING "  BMS FAULT: %s", list);
        ui_set_text(s_banner_text, b);
    } else {
        cm_overview_t o;
        cm_overview(m, now, &o);
        lv_obj_set_style_bg_color(s_banner, lv_color_hex(C_CARD), 0);
        ui_set_color(s_banner_text, C_TEXT);
        if (o.segments_reporting < CM_PACK_FITTED_SEGMENTS)
            std::snprintf(b, sizeof(b), LV_SYMBOL_OK "  No BMS faults reported  (segment detail fresh for %u/%u)",
                          o.segments_reporting, CM_PACK_FITTED_SEGMENTS);
        else
            std::snprintf(b, sizeof(b), LV_SYMBOL_OK "  No BMS faults reported");
        ui_set_text(s_banner_text, b);
    }
}
} // namespace

lv_obj_t *ui_screen(void) {
    return s_screen;
}

void ui_create(void) {
    /* Its own screen, built while the boot animation (boot_screen.c) shows. */
    s_screen = lv_obj_create(nullptr);
    lv_obj_t *scr = s_screen;
    lv_obj_set_style_bg_color(scr, lv_color_hex(C_BG), 0);
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *bar = ui_box(scr, 0, 0, UI_W, 64, C_CARD);
    lv_obj_set_style_border_side(bar, LV_BORDER_SIDE_BOTTOM, 0);
    ui_set_border(bar, C_BORDER, 1);
    field(bar, 8, 203, &s_charge, "Charge state");
    field(bar, 215, 115, &s_bms, "BMS data");
    field(bar, 334, 131, &s_can, "CAN");
    /* Charger (Finn 18/11/2026): BMS and precharge already have their own
     * places (header left, bottom strip), so only the charger is added here.
     * Full recording status lives on Settings > Logging; the REC tag stays. */
    ui_label(bar, 469, 8, &lv_font_montserrat_16, C_MUTED, "Charger");
    s_chg_dot = ui_box(bar, 469, 36, 14, 14, C_CARD);
    lv_obj_set_style_radius(s_chg_dot, LV_RADIUS_CIRCLE, 0);
    s_chg_value = ui_label(bar, 487, 30, &lv_font_montserrat_20, C_TEXT, "--");
    lv_obj_set_width(s_chg_value, UI_W - 487 - 8); /* 305 px: the longest fault text is 292 */
    lv_label_set_long_mode(s_chg_value, LV_LABEL_LONG_DOT);
    s_rec = ui_label(bar, 0, 8, &lv_font_montserrat_16, C_MUTED, "");
    lv_obj_align(s_rec, LV_ALIGN_TOP_RIGHT, -16, 8);

    s_banner = ui_box(scr, 0, 64, UI_W, 52, C_CARD);
    s_banner_text = ui_label(s_banner, 16, 14, &lv_font_montserrat_20, C_TEXT, "");
    lv_obj_set_width(s_banner_text, UI_W - 32);
    lv_label_set_long_mode(s_banner_text, LV_LABEL_LONG_DOT);

    for (unsigned p = 0; p < PageCount; p++) {
        s_body[p] = ui_box(scr, 0, UI_HEADER_H, UI_W, UI_BODY_H, C_BG);
        if (p != s_page)
            lv_obj_add_flag(s_body[p], LV_OBJ_FLAG_HIDDEN);
    }
    ui_overview_create(s_body[PageOverview]);
    ui_pack_create(s_body[PagePack]);
    ui_diag_create(s_body[PageDiag]);
    ui_segment_create(s_body[PageSegment]);
    ui_settings_create(s_body[PageSettings]);

    s_toast = ui_box(scr, 200, 400, 400, 56, C_TEXT);
    lv_obj_set_style_radius(s_toast, 8, 0);
    s_toast_text = ui_label(s_toast, 0, 0, &lv_font_montserrat_20, 0xFFFFFF, "");
    lv_obj_center(s_toast_text);
    lv_obj_add_flag(s_toast, LV_OBJ_FLAG_HIDDEN);
}

void ui_event(ui_event_t ev, uint32_t now) {
    unsigned ring = 0;
    for (unsigned i = 0; i < k_ring_len; i++)
        if (k_ring[i] == (s_page == PageSegment ? PagePack : s_page))
            ring = i;

    /* The Settings page uses the right knob and Back for its own menus. */
    if (s_page == PageSettings && ev != UI_EV_LEFT_CW && ev != UI_EV_LEFT_CCW && ev != UI_EV_LEFT_PRESS &&
        ev != UI_EV_MARK && ui_settings_event(ev, now))
        return;
    /* Diagnostics: the right knob scrolls both columns instead of jumping to Pack. */
    if (s_page == PageDiag && ui_diag_event(ev))
        return;

    switch (ev) {
    case UI_EV_LEFT_CW:
        show_page(k_ring[(ring + 1) % k_ring_len]);
        break;
    case UI_EV_LEFT_CCW:
        show_page(k_ring[(ring + k_ring_len - 1) % k_ring_len]);
        break;
    case UI_EV_LEFT_PRESS:
        show_page(PageOverview);
        break;
    case UI_EV_RIGHT_CW:
    case UI_EV_RIGHT_CCW:
        if (s_page == PageSegment) {
            s_side ^= 1u;
        } else {
            if (s_page != PagePack)
                show_page(PagePack);
            const unsigned n = CM_PACK_FITTED_SEGMENTS;
            s_selected = ev == UI_EV_RIGHT_CW ? (s_selected + 1u) % n : (s_selected + n - 1u) % n;
        }
        break;
    case UI_EV_RIGHT_PRESS:
        if (s_page == PagePack) {
            s_side = 0;
            show_page(PageSegment);
        } else if (s_page != PageSegment) {
            show_page(PagePack);
        }
        break;
    case UI_EV_BACK:
        if (s_page == PageSegment)
            show_page(PagePack);
        break;
    case UI_EV_MARK: {
        char b[48];
        const uint32_t n = logger_mark(now);
        if (n)
            std::snprintf(b, sizeof(b), "Mark %lu logged in S%04lu", static_cast<unsigned long>(n),
                          static_cast<unsigned long>(logger_status()->session));
        else
            std::snprintf(b, sizeof(b), "Mark not logged: not recording");
        toast(b, now);
        break;
    }
    }
}

void ui_update(const cm_model_t *m, uint32_t now, const ui_status_t *st) {
    update_header(m, now, st);
    switch (s_page) {
    case PageOverview:
        ui_overview_update(m, now);
        break;
    case PagePack:
        ui_pack_update(m, now, s_selected);
        break;
    case PageSegment:
        ui_segment_update(m, now, s_selected, s_side);
        break;
    case PageDiag:
        ui_diag_update(m, now, st);
        break;
    case PageSettings:
        ui_settings_update(now);
        break;
    default:
        break;
    }
    if (s_toast_until && static_cast<int32_t>(now - s_toast_until) >= 0) {
        lv_obj_add_flag(s_toast, LV_OBJ_FLAG_HIDDEN);
        s_toast_until = 0;
    }
}
