/*
 * Segment detail page body: one face of the selected segment at a time, as a
 * plain 2 x 4 grid (Finn, 17/11/2026: clearer than the drawing positions).
 * Busbars 1-4 in the left column, 5-8 in the right.
 *
 * Each tile: busbar and the cell measured there, the cell voltage, and the
 * thermistor beside it. Every value follows its own CAN group's freshness.
 * Thermistors show BMS channel numbers because the physical map is
 * unconfirmed; the label -> channel order (A-T1..B-T7 = ch4..17) is the
 * dashboard's provisional THERMISTOR_INDEX.
 */
#include <cstdio>

#include "cm_pack.h"
#include "ui_pages.hh"

namespace {
constexpr uint8_t k_no_cell = 0xFF;
constexpr int k_grid_y = 40;
constexpr int k_tile_w = 382;
constexpr int k_tile_h = 74;
constexpr int k_row_gap = 7;

struct TagDef {
    const char *label;
    uint8_t cell;    /* BMS cell index, k_no_cell for the GND busbar */
    uint8_t channel; /* BMS thermistor channel, 0 = none */
};

/* [side][column * 4 + row], busbar and cell/thermistor from segment-sides.svg. */
constexpr TagDef k_side[2][8] = {
    {
        {"A1   C0 (+)", 0, 0},
        {"A2   C2", 2, 4},
        {"A3   C4", 4, 5},
        {"A4   C6", 6, 6},
        {"A5   GND (-)", k_no_cell, 7},
        {"A6   C12", 12, 8},
        {"A7   C10", 10, 9},
        {"A8   C8", 8, 10},
    },
    {
        {"B1   C13", 13, 11},
        {"B2   C11", 11, 12},
        {"B3   C9", 9, 13},
        {"B4   C1", 1, 14},
        {"B5   C3", 3, 15},
        {"B6   C5", 5, 16},
        {"B7   C7", 7, 17},
        {nullptr, 0, 0},
    },
};

struct Tile {
    lv_obj_t *box, *label, *volt, *temp, *bal, *deg;
};

Tile s_tiles[8];
lv_obj_t *s_title, *s_status, *s_hint;
unsigned s_built_side = 2; /* which side the tile labels currently show */

lv_obj_t *chip(lv_obj_t *parent, int right, uint32_t bg, const char *text) {
    lv_obj_t *c = ui_box(parent, 0, 0, 52, 24, bg);
    lv_obj_set_style_radius(c, 4, 0);
    lv_obj_align(c, LV_ALIGN_TOP_RIGHT, -right, 8);
    lv_obj_t *l = ui_label(c, 0, 0, &lv_font_montserrat_16, 0xFFFFFF, text);
    lv_obj_center(l);
    lv_obj_add_flag(c, LV_OBJ_FLAG_HIDDEN);
    return c;
}

void show(lv_obj_t *o, bool on) {
    if (on)
        lv_obj_remove_flag(o, LV_OBJ_FLAG_HIDDEN);
    else
        lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
}
} // namespace

void ui_segment_create(lv_obj_t *body) {
    s_title = ui_label(body, 12, 8, &lv_font_montserrat_20, C_TEXT, "");
    /* Measured: the title ends at x = 207, the hint starts at x = 537 and the
     * longest status ("FAULT: Unreliable communication +10") is 306 px. */
    s_status = ui_label(body, 214, 11, &lv_font_montserrat_16, C_STALE, "");
    lv_obj_set_width(s_status, 318);
    lv_label_set_long_mode(s_status, LV_LABEL_LONG_DOT);
    s_hint = ui_label(body, 0, 11, &lv_font_montserrat_16, C_STALE, "");
    lv_obj_align(s_hint, LV_ALIGN_TOP_RIGHT, -12, 11);

    for (unsigned i = 0; i < 8; i++) {
        Tile *t = &s_tiles[i];
        const int x = i < 4 ? 12 : 12 + k_tile_w + 12;
        const int y = k_grid_y + static_cast<int>(i % 4) * (k_tile_h + k_row_gap);
        t->box = ui_box(body, x, y, k_tile_w, k_tile_h, C_CARD);
        lv_obj_set_style_radius(t->box, 6, 0);
        ui_set_border(t->box, C_BORDER, 2); /* constant width: only the colour changes */
        t->label = ui_label(t->box, 12, 8, &lv_font_montserrat_20, C_MUTED, "");
        t->volt = ui_label(t->box, 12, 36, &lv_font_montserrat_28, C_TEXT, "");
        t->temp = ui_label(t->box, 0, 0, &lv_font_montserrat_20, C_TEXT, "");
        lv_obj_align(t->temp, LV_ALIGN_BOTTOM_RIGHT, -12, -10);
        t->bal = chip(t->box, 12, C_TEXT, "BAL");
        t->deg = chip(t->box, 72, C_AMBER, "DEG");
    }
}

void ui_segment_update(const cm_model_t *m, uint32_t now, unsigned seg, unsigned side) {
    char b[48];
    const cm_segment_t *g = &m->seg[seg];

    std::snprintf(b, sizeof b, "Segment %c - Side %c", 'A' + seg, side ? 'B' : 'A');
    ui_set_text(s_title, b);
    ui_set_text(s_hint, side ? "Right knob: Side A   Back: Pack" : "Right knob: Side B   Back: Pack");

    const cm_quality_t q = cm_quality(&g->summary_rx, now, CM_TIMEOUT_SEGMENT_MS);
    if (q == CM_Q_FRESH && g->flags) {
        unsigned first = 16, n = 0;
        for (unsigned i = 16; i-- > 0;)
            if (g->flags & (1u << i)) {
                first = i;
                n++;
            }
        if (n > 1) /* same convention as the charger: first fault, then how many more */
            std::snprintf(b, sizeof b, "FAULT: %s +%u", cm_bms_segment_flag_name(first), n - 1);
        else
            std::snprintf(b, sizeof b, "FAULT: %s", cm_bms_segment_flag_name(first));
        ui_set_color(s_status, C_RED);
    } else if (q == CM_Q_STALE) {
        char age[12];
        ui_fmt_age(age, sizeof age, cm_age_ms(&g->summary_rx, now));
        std::snprintf(b, sizeof b, "Segment data STALE %s", age);
        ui_set_color(s_status, C_STALE);
    } else if (q == CM_Q_MISSING) {
        std::snprintf(b, sizeof b, "Segment data: NO DATA");
        ui_set_color(s_status, C_STALE);
    } else {
        std::snprintf(b, sizeof b, "No segment faults reported");
        ui_set_color(s_status, C_MUTED);
    }
    ui_set_text(s_status, b);

    /* Balancing and degraded flags come from the summary group: show them
     * only while it is fresh, never from a stale summary. */
    const bool summary_fresh = q == CM_Q_FRESH;
    for (unsigned i = 0; i < 8; i++) {
        const TagDef *d = &k_side[side][i];
        Tile *t = &s_tiles[i];
        show(t->box, d->label != nullptr);
        if (!d->label)
            continue;
        if (s_built_side != side)
            ui_set_text(t->label, d->label);

        bool deg = false, bal = false;
        if (d->cell != k_no_cell) {
            const cm_quality_t vq = cm_quality(&g->volt_rx[d->cell / 4], now, CM_TIMEOUT_SEGMENT_MS);
            const uint16_t mv = g->cell_mv[d->cell];
            if (vq == CM_Q_MISSING || mv == CM_MV_NONE)
                std::snprintf(b, sizeof b, "--");
            else
                ui_fmt_mv(b, sizeof b, mv);
            ui_set_text(t->volt, b);
            deg = summary_fresh && ((g->degraded >> d->cell) & 1u);
            bal = summary_fresh && ((g->balance >> d->cell) & 1u);
            ui_set_color(t->volt, vq != CM_Q_FRESH ? C_STALE : deg ? C_AMBER : C_TEXT);
        } else {
            ui_set_text(t->volt, "");
        }
        show(t->deg, deg);
        show(t->bal, bal);
        ui_set_border(t->box, deg ? C_AMBER : bal ? C_TEXT : C_BORDER, 2);

        b[0] = '\0';
        if (d->channel) {
            const cm_quality_t tq = cm_quality(&g->temp_rx[d->channel / 8], now, CM_TIMEOUT_SEGMENT_MS);
            const int8_t c = g->therm_c[d->channel];
            if (tq == CM_Q_MISSING || c == CM_TEMP_NONE)
                std::snprintf(b, sizeof b, "ch%u  --", d->channel);
            else
                std::snprintf(b, sizeof b,
                              "ch%u  %d \xC2\xB0"
                              "C",
                              d->channel, c);
            ui_set_color(t->temp, tq == CM_Q_FRESH ? C_TEXT : C_STALE);
        }
        ui_set_text(t->temp, b);
        lv_obj_align(t->temp, LV_ALIGN_BOTTOM_RIGHT, -12, -10);
    }
    s_built_side = side;
}
