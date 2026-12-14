/*
 * Pack page body: the six segment positions in the pack-top.svg arrangement
 * (side by side, A-F), scaled to the LCD. Each tile shows the hottest cell
 * sensor and the lowest cell from FRESH groups only, and a state line that
 * spells out what colour alone would imply. Right knob selects (blue outline),
 * press opens the Segment detail page.
 */
#include <cstdio>

#include "cm_pack.h"
#include "ui_pages.hh"

namespace {
constexpr int k_tile_w = 117;
constexpr int k_tile_h = 240;
constexpr int k_tile_gap = 15;
constexpr int k_tile_y = 44;

struct Tile {
    lv_obj_t *tile, *temp, *cell, *state;
};

Tile s_tiles[CM_PACK_DRAWN_SEGMENTS];
lv_obj_t *s_cover;

unsigned popcount16(uint16_t v) {
    unsigned n = 0;
    for (; v; v &= static_cast<uint16_t>(v - 1u))
        n++;
    return n;
}
} // namespace

void ui_pack_create(lv_obj_t *body) {
    ui_label(body, 12, 10, &lv_font_montserrat_20, C_TEXT, "Pack");
    s_cover = ui_label(body, 80, 12, &lv_font_montserrat_16, C_MUTED, "");
    lv_obj_t *hint = ui_label(body, 0, 12, &lv_font_montserrat_16, C_STALE, "Right knob: select, press: detail");
    lv_obj_align(hint, LV_ALIGN_TOP_RIGHT, -12, 12);

    for (unsigned s = 0; s < CM_PACK_DRAWN_SEGMENTS; s++) {
        Tile *t = &s_tiles[s];
        char name[16];
        t->tile =
            ui_box(body, 11 + static_cast<int>(s) * (k_tile_w + k_tile_gap), k_tile_y, k_tile_w, k_tile_h, C_CARD);
        lv_obj_set_style_radius(t->tile, 8, 0);
        ui_set_border(t->tile, C_BORDER, 2);
        std::snprintf(name, sizeof(name), "Seg %c", 'A' + s);
        ui_label(t->tile, 10, 8, &lv_font_montserrat_28, C_TEXT, name);
        ui_label(t->tile, 10, 56, &lv_font_montserrat_16, C_MUTED, "Max temp");
        t->temp = ui_label(t->tile, 10, 76, &lv_font_montserrat_28, C_TEXT, "--");
        ui_label(t->tile, 10, 124, &lv_font_montserrat_16, C_MUTED, "Min cell");
        t->cell = ui_label(t->tile, 10, 144, &lv_font_montserrat_20, C_TEXT, "--");
        t->state = ui_label(t->tile, 10, 190, &lv_font_montserrat_16, C_MUTED, "");
        lv_obj_set_width(t->state, k_tile_w - 20); /* 10 px clear of the border on both sides */
        lv_label_set_long_mode(t->state, LV_LABEL_LONG_WRAP);
    }
    ui_label(body, 12, k_tile_y + k_tile_h + 14, &lv_font_montserrat_16, C_MUTED,
             "Blue outline: selected.  Red: BMS fault.  Amber: degraded.  Grey: stale or no data.");
}

void ui_pack_update(const cm_model_t *m, uint32_t now, unsigned selected) {
    char b[48];
    unsigned reporting = 0;

    for (unsigned s = 0; s < CM_PACK_DRAWN_SEGMENTS; s++) {
        Tile *t = &s_tiles[s];
        const cm_segment_t *g = &m->seg[s];
        const bool fitted = s < CM_PACK_FITTED_SEGMENTS;
        const cm_quality_t q = cm_quality(&g->summary_rx, now, CM_TIMEOUT_SEGMENT_MS);

        /* Values from fresh groups only. */
        int hot = INT8_MIN;
        uint16_t low = 0xFFFF;
        bool all_fresh = true;
        for (unsigned grp = 0; grp < CM_SEG_TEMP_GROUPS; grp++) {
            if (cm_quality(&g->temp_rx[grp], now, CM_TIMEOUT_SEGMENT_MS) != CM_Q_FRESH) {
                all_fresh = false;
                continue;
            }
            for (unsigned i = 0; i < 8; i++) {
                const unsigned ch = grp * 8 + i;
                if (ch >= CM_SEG_BAL_THERMS && ch < CM_SEG_BAL_THERMS + CM_PACK_CELL_THERMS &&
                    g->therm_c[ch] != CM_TEMP_NONE && g->therm_c[ch] > hot)
                    hot = g->therm_c[ch];
            }
        }
        for (unsigned c = 0; c < CM_PACK_CELLS; c++) {
            if (cm_quality(&g->volt_rx[c / 4], now, CM_TIMEOUT_SEGMENT_MS) != CM_Q_FRESH) {
                all_fresh = false;
                continue;
            }
            if (g->cell_mv[c] != CM_MV_NONE && g->cell_mv[c] < low)
                low = g->cell_mv[c];
        }

        /* The border always carries the state colour at a constant 2 px; the
         * selection is a separate blue outline, so a selected faulty or
         * degraded tile still shows red or amber and nothing inside moves. */
        uint32_t bg = C_CARD, border = C_BORDER, ink = C_MUTED;
        const char *state = "";
        const uint16_t degraded = static_cast<uint16_t>(g->degraded & ((1u << CM_PACK_CELLS) - 1u));
        if (!fitted) {
            bg = C_BG;
            state = "Not fitted";
        } else if (q == CM_Q_MISSING) {
            bg = C_UNKNOWN;
            state = "NO DATA";
        } else if (q == CM_Q_STALE) {
            bg = C_UNKNOWN;
            char age[12];
            ui_fmt_age(age, sizeof(age), cm_age_ms(&g->summary_rx, now));
            std::snprintf(b, sizeof(b), "STALE %s", age);
            state = b;
        } else if (g->flags) {
            bg = 0xFBE9E9;
            border = ink = C_RED;
            /* Flag names are in the banner and on the detail page; keep the tile short. */
            const unsigned n = popcount16(g->flags);
            std::snprintf(b, sizeof(b), n == 1 ? "FAULT" : "%u FAULTS", n);
            state = b;
        } else if (degraded) {
            border = ink = C_AMBER;
            std::snprintf(b, sizeof(b), "! %u degraded", popcount16(degraded));
            state = b;
        } else if (!all_fresh) {
            state = "Partial data";
        } else if (g->balance) {
            std::snprintf(b, sizeof(b), "BAL %u cells",
                          popcount16(static_cast<uint16_t>(g->balance & ((1u << CM_PACK_CELLS) - 1u))));
            state = b;
        }
        if (fitted && q == CM_Q_FRESH && !(g->flags & (1u << CM_SF_DISCONNECTED)))
            reporting++;
        lv_obj_set_style_bg_color(t->tile, lv_color_hex(bg), 0);
        ui_set_border(t->tile, border, 2);
        ui_set_focus(t->tile, s == selected);
        ui_set_text(t->state, state);
        ui_set_color(t->state, ink);

        char v[24];
        if (fitted && hot != INT8_MIN)
            std::snprintf(v, sizeof(v),
                          "%d \xC2\xB0"
                          "C",
                          hot);
        ui_set_text(t->temp, fitted && hot != INT8_MIN ? v : "--");
        if (fitted && low != 0xFFFF)
            ui_fmt_mv(v, sizeof(v), low);
        ui_set_text(t->cell, fitted && low != 0xFFFF ? v : "--");
        const uint32_t value_ink = fitted && q == CM_Q_FRESH ? C_TEXT : C_STALE;
        ui_set_color(t->temp, value_ink);
        ui_set_color(t->cell, value_ink);
    }
    std::snprintf(b, sizeof(b), "%u / %u segments reporting", reporting, CM_PACK_FITTED_SEGMENTS);
    ui_set_text(s_cover, b);
}
