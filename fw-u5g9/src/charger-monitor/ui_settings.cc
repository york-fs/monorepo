/*
 * Settings page body (Finn, 17/11/2026): a menu with two sub-pages.
 *   Storage  SD card state, used/free bar with percentage, Format card (confirmed)
 *   Logging  current session, Raw CAN capture on/off
 * Right knob moves the focus (blue outline), press opens or activates, Back
 * goes up a level or cancels the format confirmation.
 */
#include <cstdio>

#include "logger.hh"
#include "sd_card.hh"
#include "settings.hh"
#include "ui_pages.hh"

namespace {
enum class Level { Menu, Storage, Logging };

Level s_level = Level::Menu;
unsigned s_focus; /* menu item */
bool s_confirm;   /* format confirmation showing */
bool s_format_requested;
const char *s_result; /* last action result line */

lv_obj_t *s_menu, *s_item[2], *s_item_sub[2];
lv_obj_t *s_storage, *s_sd_state, *s_bar_bg, *s_bar_fill, *s_bar_text, *s_format_btn, *s_storage_msg;
lv_obj_t *s_confirm_box;
lv_obj_t *s_logging, *s_log_state, *s_log_counts, *s_raw_btn, *s_raw_value;
lv_obj_t *s_title;

void show(lv_obj_t *o, bool on) {
    if (on)
        lv_obj_remove_flag(o, LV_OBJ_FLAG_HIDDEN);
    else
        lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
}

lv_obj_t *panel(lv_obj_t *body) {
    lv_obj_t *p = ui_box(body, 0, 40, UI_W, UI_BODY_H - 40, C_BG);
    lv_obj_add_flag(p, LV_OBJ_FLAG_HIDDEN);
    return p;
}

lv_obj_t *button(lv_obj_t *parent, int x, int y, int w, int h) {
    lv_obj_t *b = ui_box(parent, x, y, w, h, C_CARD);
    lv_obj_set_style_radius(b, 8, 0);
    ui_set_border(b, C_BORDER, 2);
    return b;
}

void fmt_bytes(char *b, size_t n, uint64_t bytes) {
    const auto mb = static_cast<uint32_t>(bytes >> 20);
    if (mb >= 1024u)
        std::snprintf(b, n, "%lu.%lu GB", static_cast<unsigned long>(mb / 1024u),
                      static_cast<unsigned long>(mb % 1024u * 10u / 1024u));
    else
        std::snprintf(b, n, "%lu MB", static_cast<unsigned long>(mb));
}
} // namespace

void ui_settings_create(lv_obj_t *body) {
    s_title = ui_label(body, 12, 8, &lv_font_montserrat_20, C_TEXT, "Settings");

    s_menu = ui_box(body, 0, 40, UI_W, UI_BODY_H - 40, C_BG);
    constexpr const char *names[2] = {"Storage", "Logging"};
    for (unsigned i = 0; i < 2; i++) {
        s_item[i] = button(s_menu, 12, 8 + static_cast<int>(i) * 100, UI_W - 24, 88);
        ui_label(s_item[i], 20, 12, &lv_font_montserrat_28, C_TEXT, names[i]);
        s_item_sub[i] = ui_label(s_item[i], 20, 52, &lv_font_montserrat_16, C_MUTED, "");
    }
    ui_label(s_menu, 12, 214, &lv_font_montserrat_16, C_STALE, "Right knob: choose, press: open");

    s_storage = panel(body);
    s_sd_state = ui_label(s_storage, 12, 4, &lv_font_montserrat_20, C_TEXT, "");
    s_bar_bg = ui_box(s_storage, 12, 40, UI_W - 24, 36, C_UNKNOWN);
    lv_obj_set_style_radius(s_bar_bg, 6, 0);
    s_bar_fill = ui_box(s_bar_bg, 0, 0, 0, 36, C_TEXT);
    lv_obj_set_style_radius(s_bar_fill, 6, 0);
    s_bar_text = ui_label(s_storage, 12, 84, &lv_font_montserrat_20, C_TEXT, "");
    s_format_btn = button(s_storage, 12, 124, 260, 60);
    lv_obj_t *fl = ui_label(s_format_btn, 0, 0, &lv_font_montserrat_20, C_RED, "Format card");
    lv_obj_center(fl);
    s_storage_msg = ui_label(s_storage, 12, 196, &lv_font_montserrat_16, C_MUTED, "");
    lv_obj_set_width(s_storage_msg, UI_W - 24);
    lv_label_set_long_mode(s_storage_msg, LV_LABEL_LONG_WRAP);

    s_confirm_box = ui_box(s_storage, 120, 20, 560, 220, C_CARD);
    lv_obj_set_style_radius(s_confirm_box, 10, 0);
    ui_set_border(s_confirm_box, C_RED, 4);
    ui_label(s_confirm_box, 24, 18, &lv_font_montserrat_28, C_RED, "Format SD card?");
    lv_obj_t *cm = ui_label(s_confirm_box, 24, 64, &lv_font_montserrat_20, C_TEXT,
                            "All sessions on the card will be erased. Any open session is closed first.");
    lv_obj_set_width(cm, 512);
    lv_label_set_long_mode(cm, LV_LABEL_LONG_WRAP);
    ui_label(s_confirm_box, 24, 150, &lv_font_montserrat_20, C_TEXT, "Press right knob: FORMAT");
    ui_label(s_confirm_box, 24, 180, &lv_font_montserrat_20, C_MUTED, "Back: cancel");
    lv_obj_add_flag(s_confirm_box, LV_OBJ_FLAG_HIDDEN);

    s_logging = panel(body);
    s_log_state = ui_label(s_logging, 12, 4, &lv_font_montserrat_20, C_TEXT, "");
    s_log_counts = ui_label(s_logging, 12, 34, &lv_font_montserrat_16, C_MUTED, "");
    s_raw_btn = button(s_logging, 12, 70, UI_W - 24, 64);
    ui_label(s_raw_btn, 20, 18, &lv_font_montserrat_20, C_TEXT, "Raw CAN capture");
    s_raw_value = ui_label(s_raw_btn, 0, 0, &lv_font_montserrat_20, C_TEXT, "");
    lv_obj_t *notes = ui_label(s_logging, 12, 148, &lv_font_montserrat_16, C_MUTED,
                               "Raw CAN capture writes every frame to a companion .CAN file (about 35 MB per hour). "
                               "A change applies from the next session.\n"
                               "A session starts at the first BMS data and closes after 5 minutes without it. "
                               "Each session is one CSV file in CMLOG on the card.");
    lv_obj_set_width(notes, UI_W - 24);
    lv_label_set_long_mode(notes, LV_LABEL_LONG_WRAP);
}

/* ---- events ------------------------------------------------------------- */
bool ui_settings_event(ui_event_t ev, uint32_t now) {
    static_cast<void>(now);
    if (s_confirm) {
        if (ev == UI_EV_RIGHT_PRESS) {
            s_confirm = false;
            s_format_requested = true;
            s_result = "Formatting... this can take a minute.";
        } else if (ev == UI_EV_BACK) {
            s_confirm = false;
            s_result = "Format cancelled.";
        }
        return true; /* nothing else while the question is up */
    }
    switch (s_level) {
    case Level::Menu:
        if (ev == UI_EV_RIGHT_CW || ev == UI_EV_RIGHT_CCW) {
            s_focus ^= 1u;
            return true;
        }
        if (ev == UI_EV_RIGHT_PRESS) {
            s_level = s_focus ? Level::Logging : Level::Storage;
            s_result = nullptr;
            return true;
        }
        return false;
    case Level::Storage:
        if (ev == UI_EV_RIGHT_PRESS) {
            if (sd_card_info()->state == SD_NO_CARD)
                s_result = "No card fitted.";
            else
                s_confirm = true;
            return true;
        }
        break;
    case Level::Logging:
        if (ev == UI_EV_RIGHT_PRESS) {
            const bool on = !settings_get()->raw_can_capture;
            s_result = settings_set_raw_can(on) ? nullptr : "Could not save the setting.";
            logger_settings_changed();
            return true;
        }
        break;
    }
    if (ev == UI_EV_BACK) {
        s_level = Level::Menu;
        return true;
    }
    return ev == UI_EV_RIGHT_CW || ev == UI_EV_RIGHT_CCW; /* one control per sub-page: nothing to move */
}

bool ui_settings_take_format_request(void) {
    const bool r = s_format_requested;
    s_format_requested = false;
    return r;
}

void ui_settings_format_done(bool ok) {
    s_result = ok ? "Card formatted." : "Format failed: check the card.";
}

void ui_settings_on_leave(void) {
    if (s_confirm) {
        s_confirm = false;
        s_result = "Format cancelled.";
    }
}

/* ---- update ------------------------------------------------------------- */
void ui_settings_update(uint32_t now) {
    static_cast<void>(now);
    char b[96], f[24], t[24];
    const sd_info_t *sd = sd_card_info();
    const log_status_t *ls = logger_status();

    show(s_menu, s_level == Level::Menu);
    show(s_storage, s_level == Level::Storage);
    show(s_logging, s_level == Level::Logging);
    ui_set_text(s_title, s_level == Level::Menu      ? "Settings"
                         : s_level == Level::Storage ? "Settings > Storage"
                                                     : "Settings > Logging");

    /* Menu summaries and focus. */
    const char *sd_text = sd->state == SD_READY ? nullptr : sd->state == SD_ERROR ? "SD card error" : "No SD card";
    if (!sd_text && !sd->free_known) {
        std::snprintf(b, sizeof b, "SD card ready, counting free space...");
    } else if (!sd_text) {
        fmt_bytes(f, sizeof f, sd->free_bytes);
        std::snprintf(b, sizeof b, "SD card: %s free", f);
    }
    ui_set_text(s_item_sub[0], sd_text ? sd_text : b);
    /* Recording status moved here from the header (Finn 18/11/2026; the header keeps a REC tag). */
    char rec[32];
    switch (ls->state) {
    case LOG_RECORDING:
        std::snprintf(rec, sizeof rec, "Recording S%04lu", static_cast<unsigned long>(ls->session));
        break;
    case LOG_WAITING:
        std::snprintf(rec, sizeof rec, "Waiting for BMS");
        break;
    case LOG_FORMATTING:
        std::snprintf(rec, sizeof rec, "Formatting card");
        break;
    case LOG_CARD_ERROR:
        std::snprintf(rec, sizeof rec, "SD card error");
        break;
    case LOG_CARD_FULL:
        std::snprintf(rec, sizeof rec, "SD card full");
        break;
    default:
        std::snprintf(rec, sizeof rec, "No SD card");
        break;
    }
    std::snprintf(b, sizeof b, "%s    Raw CAN capture: %s", rec, settings_get()->raw_can_capture ? "On" : "Off");
    ui_set_text(s_item_sub[1], b);
    for (unsigned i = 0; i < 2; i++)
        ui_set_focus(s_item[i], i == s_focus);

    /* Storage. */
    if (sd->state == SD_READY && !sd->free_known) {
        fmt_bytes(t, sizeof t, sd->total_bytes);
        std::snprintf(b, sizeof b, "SD card ready (%s, %s)", sd->exfat ? "exFAT" : "FAT32", t);
        ui_set_text(s_sd_state, b);
        lv_obj_set_width(s_bar_fill, 0);
        ui_set_text(s_bar_text, "Counting free space...");
    } else if (sd->state == SD_READY && sd->total_bytes) {
        const uint64_t used = sd->free_bytes < sd->total_bytes ? sd->total_bytes - sd->free_bytes : 0u;
        const auto used_pct = static_cast<uint32_t>(used * 100u / sd->total_bytes);
        fmt_bytes(f, sizeof f, sd->free_bytes);
        fmt_bytes(t, sizeof t, sd->total_bytes);
        std::snprintf(b, sizeof b, "SD card ready (%s)", sd->exfat ? "exFAT" : "FAT32");
        ui_set_text(s_sd_state, b);
        lv_obj_set_width(s_bar_fill, static_cast<int32_t>((UI_W - 24) * used_pct / 100u));
        std::snprintf(b, sizeof b, "%lu%% used    %s free of %s", static_cast<unsigned long>(used_pct), f, t);
        ui_set_text(s_bar_text, b);
    } else {
        ui_set_text(s_sd_state, sd->state == SD_ERROR ? "SD card error (unformatted or failed)" : "No SD card");
        lv_obj_set_width(s_bar_fill, 0);
        ui_set_text(s_bar_text, "--");
    }
    ui_set_color(s_sd_state, sd->state == SD_READY ? C_TEXT : sd->state == SD_ERROR ? C_AMBER : C_STALE);
    ui_set_focus(s_format_btn, true); /* the only control on this page: always focused */
    ui_set_text(s_storage_msg, s_result && s_level == Level::Storage ? s_result : "Press right knob to format.");
    show(s_confirm_box, s_confirm);

    /* Logging. */
    switch (ls->state) {
    case LOG_RECORDING:
        std::snprintf(b, sizeof b, "Recording session S%04lu", static_cast<unsigned long>(ls->session));
        break;
    case LOG_WAITING:
        std::snprintf(b, sizeof b, "Waiting for BMS data");
        break;
    case LOG_FORMATTING:
        std::snprintf(b, sizeof b, "Formatting card");
        break;
    case LOG_CARD_ERROR:
        std::snprintf(b, sizeof b, "SD card error: not recording");
        break;
    case LOG_CARD_FULL:
        std::snprintf(b, sizeof b, "SD card full: not recording");
        break;
    default:
        std::snprintf(b, sizeof b, "No SD card: not recording");
        break;
    }
    ui_set_text(s_log_state, b);
    if (ls->session)
        std::snprintf(b, sizeof b, "%lu records, %lu dropped%s", static_cast<unsigned long>(ls->records),
                      static_cast<unsigned long>(ls->dropped), ls->raw_can ? ", raw CAN on" : "");
    else
        b[0] = '\0';
    ui_set_text(s_log_counts, b);
    ui_set_text(s_raw_value, settings_get()->raw_can_capture ? "ON" : "Off");
    lv_obj_align(s_raw_value, LV_ALIGN_RIGHT_MID, -20, 0);
    ui_set_focus(s_raw_btn, true);
}
