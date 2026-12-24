/*
 * Diagnostics page body: both current channels, raw BMS, precharge and charger flags
 * with their meanings, the age of every message group, and local CAN, link
 * and storage status. Plain text in two columns.
 */
#include <cstdarg>
#include <cstdio>
#include <cstring>

#include "cm_pack.h"
#include "logger.hh"
#include "rtc_clock.hh"
#include "sd_card.hh"
#include "ui_pages.hh"
#include "watchdog.hh"

namespace {
/* Both columns are longer than a card on a normal cart (Precharge standby
 * flags, idle charger bits, wrapped lines), so each card holds a clipped
 * viewport and the right knob scrolls both columns together. */
constexpr int k_card_y = 36;
constexpr int k_card_h = UI_BODY_H - k_card_y - 8;
constexpr int k_view_y = 36;
constexpr int k_view_h = 270;     /* 15 lines of montserrat_16 (18 px) */
constexpr int k_scroll_step = 36; /* two lines per detent */

lv_obj_t *s_left, *s_right, *s_hint;
int32_t s_scroll;

lv_obj_t *viewport(lv_obj_t *card, lv_obj_t **label) {
    lv_obj_t *v = ui_box(card, 16, k_view_y, 350, k_view_h, C_CARD); /* children are clipped to it */
    *label = ui_label(v, 0, 0, &lv_font_montserrat_16, C_TEXT, "");
    lv_obj_set_width(*label, 350);
    lv_label_set_long_mode(*label, LV_LABEL_LONG_WRAP);
    return v;
}

int32_t max_scroll(void) {
    lv_obj_update_layout(s_left);
    lv_obj_update_layout(s_right);
    const int32_t h = LV_MAX(lv_obj_get_height(s_left), lv_obj_get_height(s_right));
    return h > k_view_h ? h - k_view_h : 0;
}

void apply_scroll(void) {
    const int32_t max = max_scroll();
    s_scroll = LV_CLAMP(0, s_scroll, max);
    lv_obj_set_y(s_left, -s_scroll);
    lv_obj_set_y(s_right, -s_scroll);
    const char *hint = "";
    if (max > 0)
        hint = s_scroll == 0     ? "Right knob: scroll " LV_SYMBOL_DOWN
               : s_scroll == max ? "Right knob: scroll " LV_SYMBOL_UP
                                 : "Right knob: scroll " LV_SYMBOL_UP LV_SYMBOL_DOWN;
    ui_set_text(s_hint, hint);
}

/* Appends to a fixed buffer, never overflowing it. */
struct Sb {
    char *buf;
    size_t size, len;
};

#if defined(__GNUC__)
__attribute__((format(printf, 2, 3)))
#endif
void sb(Sb *s, const char *fmt, ...) {
    if (s->len + 1 >= s->size)
        return;
    std::va_list ap;
    va_start(ap, fmt);
    const int n = std::vsnprintf(s->buf + s->len, s->size - s->len, fmt, ap);
    va_end(ap);
    if (n > 0)
        s->len = s->len + static_cast<size_t>(n) < s->size ? s->len + static_cast<size_t>(n) : s->size - 1;
}

void age(Sb *s, const char *name, const cm_rx_t *rx, uint32_t now, uint32_t timeout) {
    const cm_quality_t q = cm_quality(rx, now, timeout);
    if (q == CM_Q_MISSING)
        sb(s, "%s: never\n", name);
    else
        sb(s, "%s: %lu ms%s\n", name, static_cast<unsigned long>(cm_age_ms(rx, now)), q == CM_Q_STALE ? " STALE" : "");
}

void flag_list(Sb *s, uint16_t flags, const char *(*name)(unsigned), unsigned count) {
    if (!flags) {
        sb(s, "  none\n");
        return;
    }
    for (unsigned b = 0; b < 16; b++)
        if (flags & (1u << b))
            sb(s, "  bit %u %s\n", b, b < count ? name(b) : "(unknown)");
}
} // namespace

void ui_diag_create(lv_obj_t *body) {
    ui_label(body, 12, 8, &lv_font_montserrat_20, C_TEXT, "Diagnostics");
    s_hint = ui_label(body, 0, 10, &lv_font_montserrat_16, C_STALE, "");
    lv_obj_align(s_hint, LV_ALIGN_TOP_RIGHT, -12, 10);
    lv_obj_t *l = ui_card(body, 12, k_card_y, 382, k_card_h, "BMS, precharge, charger (raw)", nullptr);
    lv_obj_t *r = ui_card(body, 406, k_card_y, 382, k_card_h, "Data ages and local status", nullptr);
    viewport(l, &s_left);
    viewport(r, &s_right);
}

bool ui_diag_event(ui_event_t ev) {
    if (ev != UI_EV_RIGHT_CW && ev != UI_EV_RIGHT_CCW)
        return false;
    s_scroll += ev == UI_EV_RIGHT_CW ? k_scroll_step : -k_scroll_step;
    apply_scroll();
    return true;
}

void ui_diag_reset_scroll(void) {
    s_scroll = 0;
    if (s_left)
        apply_scroll();
}

void ui_diag_update(const cm_model_t *m, uint32_t now, const ui_status_t *st) {
    static char lbuf[1024], rbuf[1024];
    Sb l = {lbuf, sizeof lbuf, 0}, r = {rbuf, sizeof rbuf, 0};
    lbuf[0] = rbuf[0] = '\0';

    if (m->bms_current_rx.count)
        sb(&l, "HV+ sensor %ld mA, HV- sensor %ld mA\n", static_cast<long>(m->current_pos_ma),
           static_cast<long>(m->current_neg_ma));
    else
        sb(&l, "Current: no data\n");
    sb(&l, "BMS flags 0x%04X, I2C errors %lu\n", m->bms_flags, static_cast<unsigned long>(m->bms_i2c_errors));
    flag_list(&l, m->bms_flags, cm_bms_master_flag_name, CM_MF_COUNT);
    if (m->bms_node.rx3.count)
        sb(&l, "BMS up %lu s, MCU %d C, CAN lost rx %lu tx %lu\n",
           static_cast<unsigned long>(m->bms_node.uptime_ms / 1000u), m->bms_node.mcu_temp_c,
           static_cast<unsigned long>(m->bms_node.can_lost_rx), static_cast<unsigned long>(m->bms_node.can_lost_tx));
    if (m->pre_rx.count) {
        sb(&l, "Precharge %s, relays 0x%X, flags 0x%04X\n", cm_pre_state_name(m->pre_state),
           m->pre_relays & CM_CART_RELAY_MASK, m->pre_flags & CM_CART_PRE_FLAGS);
        flag_list(&l, m->pre_flags & CM_CART_PRE_FLAGS, cm_pre_flag_name, CM_PF_COUNT);
        sb(&l, "TS %u V, precharge %u V\n", m->pre_tractive_v, m->pre_precharge_v);
    } else {
        sb(&l, "Precharge: no data\n");
    }
    if (m->elcon_rx.count) {
        sb(&l, "Charger %u.%u V %u.%u A, status 0x%02X\n", m->elcon_out_dv / 10u, m->elcon_out_dv % 10u,
           m->elcon_out_da / 10u, m->elcon_out_da % 10u, m->elcon_flags);
        flag_list(&l, m->elcon_flags, cm_elcon_flag_name, CM_EF_COUNT);
    } else {
        sb(&l, "Charger: no data\n");
    }

    age(&r, "BMS status", &m->bms_status_rx, now, CM_TIMEOUT_FAST_MS);
    age(&r, "Current", &m->bms_current_rx, now, CM_TIMEOUT_FAST_MS);
    age(&r, "Summary", &m->bms_summary_rx, now, CM_TIMEOUT_FAST_MS);
    age(&r, "Charge state", &m->bms_charge_rx, now, CM_TIMEOUT_CHARGE_MS);
    age(&r, "Precharge", &m->pre_rx, now, CM_TIMEOUT_FAST_MS);
    age(&r, "Charger", &m->elcon_rx, now, CM_TIMEOUT_ELCON_MS);
    for (unsigned s = 0; s < CM_PACK_FITTED_SEGMENTS; s++) {
        /* Oldest of the segment's 8 groups: one number per segment. */
        const cm_segment_t *g = &m->seg[s];
        const cm_rx_t *worst = &g->summary_rx;
        for (unsigned i = 0; i < CM_SEG_VOLT_GROUPS; i++)
            if (!g->volt_rx[i].count || (worst->count && cm_age_ms(&g->volt_rx[i], now) > cm_age_ms(worst, now)))
                worst = &g->volt_rx[i];
        for (unsigned i = 0; i < CM_SEG_TEMP_GROUPS; i++)
            if (!g->temp_rx[i].count || (worst->count && cm_age_ms(&g->temp_rx[i], now) > cm_age_ms(worst, now)))
                worst = &g->temp_rx[i];
        char name[24];
        std::snprintf(name, sizeof name, "Seg %c oldest group", 'A' + s);
        age(&r, name, worst, now, CM_TIMEOUT_SEGMENT_MS);
    }
    sb(&l, "\nCAN %lu kbit/s, listen-only %s\n", static_cast<unsigned long>(st->can_bitrate / 1000u),
       st->can_running ? "ON" : "OFF!");
    sb(&l, "  rx %lu, dropped %lu, FIFO lost %lu\n", static_cast<unsigned long>(st->can_rx),
       static_cast<unsigned long>(st->can_queue_drops), static_cast<unsigned long>(st->can_fifo_lost));
    sb(&l, "  REC %lu, LEC %lu%s%s\n", static_cast<unsigned long>(st->can_rec), static_cast<unsigned long>(st->can_lec),
       st->can_error_passive ? ", ERROR PASSIVE" : "", st->can_bus_off ? ", BUS OFF" : "");

    sb(&r, "\nLink: replay %lu, rx err %lu, dropped rx %lu tx %lu\n", static_cast<unsigned long>(st->replay_frames),
       static_cast<unsigned long>(st->link_rx_errors), static_cast<unsigned long>(st->link_rx_dropped_lines),
       static_cast<unsigned long>(st->link_tx_dropped_lines));
    const sd_info_t *sd = sd_card_info();
    const log_status_t *ls = logger_status();
    if (sd->state == SD_READY && !sd->free_known)
        sb(&r, "SD: ready, %lu MB, counting free space\n", static_cast<unsigned long>(sd->total_bytes >> 20));
    else if (sd->state == SD_READY)
        sb(&r, "SD: %lu MB free of %lu MB, %s\n", static_cast<unsigned long>(sd->free_bytes >> 20),
           static_cast<unsigned long>(sd->total_bytes >> 20), sd->exfat ? "exFAT" : "FAT32");
    else
        sb(&r, "SD: %s (FatFs code %d)\n", sd->state == SD_ERROR ? "error" : "no card", sd->last_fresult);
    if (ls->state == LOG_CARD_FULL)
        sb(&r, "SD card full: not recording\n");
    sb(&r, "Log: S%04lu, %lu rec, %lu dropped, marks %lu\n", static_cast<unsigned long>(ls->session),
       static_cast<unsigned long>(ls->records), static_cast<unsigned long>(ls->dropped),
       static_cast<unsigned long>(st->marks));
    char iso[24];
    rtc_clock_iso(iso, sizeof iso);
    sb(&r, "Clock: %s\n", iso[0] ? iso : "not set (open the web page to set it)");
    sb(&r, "FW %s, up %lu s\nLast reset: %s", st->fw_version, static_cast<unsigned long>(now / 1000u),
       watchdog_reset_cause());
    if (st->fault_pc)
        sb(&r, ", hard fault at 0x%08lX", static_cast<unsigned long>(st->fault_pc));
    sb(&r, "\nPack map %s", CM_PACK_MAP_ID);

    ui_set_text(s_left, lbuf);
    ui_set_text(s_right, rbuf);
    apply_scroll(); /* the text length changes with the flags: keep the offset in range */
}
