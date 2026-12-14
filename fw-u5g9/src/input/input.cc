/*
 * Controls: two push encoders and two buttons.
 *
 *   Left encoder  TIM2 (PA0/PA1), push PA2   Right encoder TIM3 (PA6/PA7), push PA8
 *   Button 1 PC0 = Back                      Button 2 PC1 = Mark (hold 0.5 s)
 *
 * All switches are read active-low (pull-ups on the board, switch to GND on
 * pin 1 of each connector). Debounce: a level must hold for k_debounce_ms.
 *
 * UNVERIFIED on hardware (encoders and buttons not fitted on the bench yet):
 * counts per detent and turn direction. Change k_enc_counts_per_detent / k_enc_*_dir.
 */
#include "input.hh"

#include <cstddef>
#include <cstring>
#include <iterator>

#include "board.hh"

namespace {
constexpr int k_enc_counts_per_detent = 4; // typical for TI12 x4 decoding; check on hardware
constexpr int k_enc_left_dir = 1;          // set to -1 if clockwise turns the wrong way
constexpr int k_enc_right_dir = 1;
constexpr uint32_t k_debounce_ms = 20u;
constexpr uint32_t k_mark_hold_ms = 500u;

struct Button {
    bool stable; // debounced level: true = pressed
    bool last_raw;
    uint32_t changed_ms;
    uint32_t pressed_ms;
    bool fired; // hold action already sent for this press
};

enum ButtonIndex : unsigned { BTN_LEFT, BTN_RIGHT, BTN_BACK, BTN_MARK, BTN_COUNT };

Button s_btn[BTN_COUNT];

uint16_t s_enc_last[2];
int32_t s_enc_accum[2];

// Returns +1/-1 per detent, 0 if no full detent yet.
int encoder_step(unsigned idx, int dir) {
    const uint16_t cnt = board_encoder(idx);
    s_enc_accum[idx] += static_cast<int16_t>(cnt - s_enc_last[idx]) * dir;
    s_enc_last[idx] = cnt;
    if (s_enc_accum[idx] >= k_enc_counts_per_detent) {
        s_enc_accum[idx] -= k_enc_counts_per_detent;
        return 1;
    }
    if (s_enc_accum[idx] <= -k_enc_counts_per_detent) {
        s_enc_accum[idx] += k_enc_counts_per_detent;
        return -1;
    }
    return 0;
}

// Updates the debounced state; returns +1 on press edge, -1 on release edge.
int button_edge(Button *b, uint32_t now_ms) {
    const bool raw = board_pressed(static_cast<unsigned>(b - s_btn));
    if (raw != b->last_raw) {
        b->last_raw = raw;
        b->changed_ms = now_ms;
        return 0;
    }
    if (raw == b->stable || now_ms - b->changed_ms < k_debounce_ms)
        return 0;
    b->stable = raw;
    if (raw) {
        b->pressed_ms = now_ms;
        b->fired = false;
        return 1;
    }
    return -1;
}
} // namespace

void input_init(void) {
    s_enc_last[0] = board_encoder(0);
    s_enc_last[1] = board_encoder(1);
    const uint32_t now_ms = uptime_ms();
    for (unsigned i = 0; i < BTN_COUNT; i++) {
        s_btn[i].last_raw = s_btn[i].stable = board_pressed(i);
        s_btn[i].changed_ms = now_ms;
        s_btn[i].fired = true; // a switch held at boot must be released first
    }
}

bool input_poll(uint32_t now_ms, ui_event_t *ev) {
    int step = encoder_step(0, k_enc_left_dir);
    if (step) {
        *ev = step > 0 ? UI_EV_LEFT_CW : UI_EV_LEFT_CCW;
        return true;
    }
    step = encoder_step(1, k_enc_right_dir);
    if (step) {
        *ev = step > 0 ? UI_EV_RIGHT_CW : UI_EV_RIGHT_CCW;
        return true;
    }

    static constexpr ui_event_t on_press[BTN_COUNT] = {
        UI_EV_LEFT_PRESS,
        UI_EV_RIGHT_PRESS,
        UI_EV_BACK,
        UI_EV_MARK,
    };
    for (unsigned i = 0; i < BTN_COUNT; i++) {
        Button *b = &s_btn[i];
        const int edge = button_edge(b, now_ms);
        if (i == BTN_MARK) {
            // Mark fires once after a 0.5 s hold, so a brush can't add a mark.
            if (b->stable && !b->fired && now_ms - b->pressed_ms >= k_mark_hold_ms) {
                b->fired = true;
                *ev = UI_EV_MARK;
                return true;
            }
        } else if (edge > 0) {
            b->fired = true;
            *ev = on_press[i];
            return true;
        }
    }
    return false;
}

bool input_parse_key_line(const char *line, ui_event_t *ev) {
    struct KeyMap {
        const char *name;
        ui_event_t ev;
    };
    static constexpr KeyMap k_keys[] = {
        {"L+", UI_EV_LEFT_CW},   {"L-", UI_EV_LEFT_CCW},    {"LP", UI_EV_LEFT_PRESS}, {"R+", UI_EV_RIGHT_CW},
        {"R-", UI_EV_RIGHT_CCW}, {"RP", UI_EV_RIGHT_PRESS}, {"BACK", UI_EV_BACK},     {"MARK", UI_EV_MARK},
    };
    if (std::strncmp(line, "K,", 2) != 0)
        return false;
    for (std::size_t i = 0; i < std::size(k_keys); i++)
        if (std::strcmp(line + 2, k_keys[i].name) == 0) {
            *ev = k_keys[i].ev;
            return true;
        }
    return false;
}
