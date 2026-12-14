/*
 * Overview page body (approved by Finn 17/11/2026):
 *   cards  cell voltage | pack current (both sensors) | hottest cell sensor
 *   strip  precharge state (+ FAULT tag), four relays, tractive voltage
 * The charger sits in the shared header (ui.c), not here.
 * Meaning is always carried by text as well as colour: stale values are grey
 * AND tagged "STALE", missing values read "--" AND "NO DATA".
 */
#include <cstdio>

#include "cm_derived.h"
#include "cm_pack.h"
#include "ui_pages.hh"

namespace {
lv_obj_t *s_volt_tag, *s_vmax, *s_vmin, *s_vspread, *s_vnote;
lv_obj_t *s_cur_tag, *s_ipos, *s_ineg;
lv_obj_t *s_temp_tag, *s_tmax, *s_tloc, *s_cover;
lv_obj_t *s_pre_state, *s_pre_tag, *s_ts;
lv_obj_t *s_relay[CM_RELAY_COUNT], *s_relay_name[CM_RELAY_COUNT], *s_relay_text[CM_RELAY_COUNT];
} // namespace

void ui_overview_create(lv_obj_t *body) {
    lv_obj_t *c1 = ui_card(body, 12, 12, 252, 260, "Cell voltage", &s_volt_tag);
    ui_label(c1, 16, 44, &lv_font_montserrat_16, C_MUTED, "Highest");
    s_vmax = ui_label(c1, 16, 64, &lv_font_montserrat_48, C_TEXT, "--");
    ui_label(c1, 16, 130, &lv_font_montserrat_16, C_MUTED, "Lowest");
    s_vmin = ui_label(c1, 110, 124, &lv_font_montserrat_28, C_TEXT, "--");
    ui_label(c1, 16, 176, &lv_font_montserrat_16, C_MUTED, "Spread");
    s_vspread = ui_label(c1, 110, 170, &lv_font_montserrat_28, C_TEXT, "--");
    s_vnote = ui_label(c1, 16, 222, &lv_font_montserrat_16, C_AMBER, "");

    lv_obj_t *c2 = ui_card(body, 274, 12, 252, 260, "Pack current", &s_cur_tag);
    ui_label(c2, 16, 44, &lv_font_montserrat_16, C_MUTED, "HV+ sensor");
    s_ipos = ui_label(c2, 16, 64, &lv_font_montserrat_48, C_TEXT, "--");
    ui_label(c2, 16, 130, &lv_font_montserrat_16, C_MUTED, "HV- sensor");
    s_ineg = ui_label(c2, 16, 150, &lv_font_montserrat_48, C_TEXT, "--");
    ui_label(c2, 16, 222, &lv_font_montserrat_16, C_STALE, "Sign not yet confirmed");

    lv_obj_t *c3 = ui_card(body, 536, 12, 252, 260, "Hottest cell sensor", &s_temp_tag);
    lv_obj_align(s_temp_tag, LV_ALIGN_TOP_LEFT, 16, 38); /* coverage note under the title */
    lv_obj_set_width(s_temp_tag, 218);
    lv_label_set_long_mode(s_temp_tag, LV_LABEL_LONG_DOT);
    s_tmax = ui_label(c3, 16, 64, &lv_font_montserrat_48, C_TEXT, "--");
    s_tloc = ui_label(c3, 16, 130, &lv_font_montserrat_20, C_MUTED, "");
    ui_label(c3, 16, 176, &lv_font_montserrat_16, C_MUTED, "Segments reporting");
    s_cover = ui_label(c3, 16, 196, &lv_font_montserrat_28, C_TEXT, "--");

    lv_obj_t *strip = ui_box(body, 0, UI_BODY_H - 80, UI_W, 80, C_CARD);
    lv_obj_set_style_border_side(strip, LV_BORDER_SIDE_TOP, 0);
    ui_set_border(strip, C_BORDER, 1);
    /* Measured: "Precharge" ends at x = 100, "STALE 59m" is 92 px, "Precharge
     * hold" (20 px) 157 px; the first relay box starts at x = 212. */
    ui_label(strip, 16, 10, &lv_font_montserrat_16, C_MUTED, "Precharge");
    s_pre_tag = ui_label(strip, 108, 10, &lv_font_montserrat_16, C_STALE, "");
    lv_obj_set_width(s_pre_tag, 96);
    lv_label_set_long_mode(s_pre_tag, LV_LABEL_LONG_DOT);
    s_pre_state = ui_label(strip, 16, 36, &lv_font_montserrat_20, C_TEXT, "--");
    lv_obj_set_width(s_pre_state, 190);
    lv_label_set_long_mode(s_pre_state, LV_LABEL_LONG_DOT);
    /* Screen order AIR+, AIR-, Precharge, Discharge (relay bit -> slot). */
    constexpr unsigned slot_of[CM_RELAY_COUNT] = {3, 2, 0, 1};
    for (unsigned r = 0; r < CM_RELAY_COUNT; r++) {
        s_relay[r] = ui_box(strip, 212 + static_cast<int>(slot_of[r]) * 105, 10, 100, 60, C_CARD);
        lv_obj_set_style_radius(s_relay[r], 6, 0);
        ui_set_border(s_relay[r], C_BORDER, 2);
        s_relay_name[r] = ui_label(s_relay[r], 0, 6, &lv_font_montserrat_16, C_MUTED, cm_pre_relay_name(r));
        lv_obj_align(s_relay_name[r], LV_ALIGN_TOP_MID, 0, 6);
        s_relay_text[r] = ui_label(s_relay[r], 0, 30, &lv_font_montserrat_16, C_TEXT, "--");
        lv_obj_align(s_relay_text[r], LV_ALIGN_TOP_MID, 0, 30);
    }
    ui_label(strip, 638, 10, &lv_font_montserrat_16, C_MUTED, "Tractive voltage");
    s_ts = ui_label(strip, 638, 32, &lv_font_montserrat_28, C_TEXT, "--");
}

void ui_overview_update(const cm_model_t *m, uint32_t now) {
    char b[48];
    cm_overview_t o;
    cm_overview(m, now, &o);

    /* Cell voltage from the BMS summary (0x202). */
    const bool v_live = ui_quality_tag(s_volt_tag, &m->bms_summary_rx, now, CM_TIMEOUT_FAST_MS);
    const bool v_have = m->bms_summary_rx.count && m->min_cell_mv <= m->max_cell_mv;
    if (v_have) {
        ui_fmt_mv(b, sizeof(b), m->max_cell_mv);
        ui_set_text(s_vmax, b);
        ui_fmt_mv(b, sizeof(b), m->min_cell_mv);
        ui_set_text(s_vmin, b);
        std::snprintf(b, sizeof(b), "%u mV", m->max_cell_mv - m->min_cell_mv);
        ui_set_text(s_vspread, b);
    } else {
        ui_set_text(s_vmax, "--");
        ui_set_text(s_vmin, "--");
        ui_set_text(s_vspread, "--");
    }
    const uint32_t vc = v_live ? C_TEXT : C_STALE;
    ui_set_color(s_vmax, vc);
    ui_set_color(s_vmin, vc);
    ui_set_color(s_vspread, vc);
    if (o.degraded_cells)
        std::snprintf(b, sizeof(b), "! %u degraded cell reading%s", o.degraded_cells, o.degraded_cells == 1 ? "" : "s");
    else
        b[0] = '\0';
    ui_set_text(s_vnote, b);

    /* Currents: both sensors, equal weight, until the headline is confirmed. */
    const bool i_live = ui_quality_tag(s_cur_tag, &m->bms_current_rx, now, CM_TIMEOUT_FAST_MS);
    if (m->bms_current_rx.count) {
        ui_fmt_ma(b, sizeof(b), m->current_pos_ma);
        ui_set_text(s_ipos, b);
        ui_fmt_ma(b, sizeof(b), m->current_neg_ma);
        ui_set_text(s_ineg, b);
    } else {
        ui_set_text(s_ipos, "--");
        ui_set_text(s_ineg, "--");
    }
    ui_set_color(s_ipos, i_live ? C_TEXT : C_STALE);
    ui_set_color(s_ineg, i_live ? C_TEXT : C_STALE);

    /* Hottest cell sensor from fresh segment temperature groups only. */
    if (o.hottest_valid) {
        std::snprintf(b, sizeof(b),
                      "%d \xC2\xB0"
                      "C",
                      o.hottest_c);
        ui_set_text(s_tmax, b);
        ui_set_color(s_tmax, C_TEXT);
        std::snprintf(b, sizeof(b), "Seg %c, channel %u", 'A' + o.hottest_seg, o.hottest_channel);
        ui_set_text(s_tloc, b);
    } else {
        ui_set_text(s_tmax, "--");
        ui_set_color(s_tmax, C_STALE);
        ui_set_text(s_tloc, "No fresh readings");
    }
    if (o.temp_segments < CM_PACK_FITTED_SEGMENTS && o.hottest_valid) {
        std::snprintf(b, sizeof(b), "Partial (%u of %u segments)", o.temp_segments, CM_PACK_FITTED_SEGMENTS);
        ui_set_text(s_temp_tag, b);
        ui_set_color(s_temp_tag, C_MUTED);
    } else {
        ui_set_text(s_temp_tag, "");
    }
    std::snprintf(b, sizeof(b), "%u / %u", o.segments_reporting, CM_PACK_FITTED_SEGMENTS);
    ui_set_text(s_cover, b);

    /* Precharge: closed = filled, open = outline, grey when stale. */
    const bool p_live = ui_quality_tag(s_pre_tag, &m->pre_rx, now, CM_TIMEOUT_FAST_MS);
    const bool p_have = m->pre_rx.count != 0;
    if (p_live && (m->pre_flags & CM_PRE_FAULT_MASK)) { /* flag names on Diagnostics */
        ui_set_text(s_pre_tag, "FAULT");
        ui_set_color(s_pre_tag, C_RED);
    }
    ui_set_text(s_pre_state, p_have ? cm_pre_state_name(m->pre_state) : "--");
    ui_set_color(s_pre_state, p_live ? C_TEXT : C_STALE);
    const uint32_t ink = p_live ? C_TEXT : C_STALE;
    for (unsigned r = 0; r < CM_RELAY_COUNT; r++) {
        const bool closed = p_have && ((m->pre_relays >> r) & 1u);
        ui_set_text(s_relay_text[r], !p_have ? "--" : closed ? "CLOSED" : "open");
        ui_set_border(s_relay[r], p_have ? ink : C_BORDER, 2);
        lv_obj_set_style_bg_color(s_relay[r], lv_color_hex(closed ? ink : C_CARD), 0);
        ui_set_color(s_relay_text[r], closed ? 0xFFFFFF : p_have ? ink : C_STALE);
        ui_set_color(s_relay_name[r], closed ? 0xFFFFFF : p_have ? C_MUTED : C_STALE);
    }
    if (p_have)
        std::snprintf(b, sizeof(b), "%u V", m->pre_tractive_v);
    ui_set_text(s_ts, p_have ? b : "--");
    ui_set_color(s_ts, p_live ? C_TEXT : C_STALE);
}
