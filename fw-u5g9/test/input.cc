/* Controls (input.cc) against fake switches, encoder counters and clock:
 * debounce, Back, the 0.5 s Mark hold, a switch held at boot, and encoder
 * detents in both directions including counter wrap. Encoder direction and
 * counts per detent are still unconfirmed on hardware; this checks the code
 * as configured (4 counts per detent, both directions +1). */
#include "input.hh"
#include "board.hh"
#include <gtest/gtest.h>

#include <cstring>
#include <iterator>

namespace {
enum { LEFT_PUSH, RIGHT_PUSH, BACK, MARK };

uint32_t s_now;
bool s_pressed[4];
uint16_t s_enc[2];
ui_event_t s_ev[64];
unsigned s_n;

/* Advance the clock 1 ms at a time, polling each millisecond until idle. */
void run(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
        s_now++;
        ui_event_t ev;
        while (input_poll(s_now, &ev)) {
            ASSERT_TRUE(s_n < std::size(s_ev));
            s_ev[s_n++] = ev;
        }
    }
}

unsigned take(ui_event_t want) {
    unsigned n = 0;
    for (unsigned i = 0; i < s_n; i++)
        n += s_ev[i] == want;
    s_n = 0;
    return n;
}

void reset(bool mark_held) {
    std::memset(s_pressed, 0, sizeof(s_pressed));
    s_pressed[MARK] = mark_held;
    s_enc[0] = s_enc[1] = 0;
    s_now = 1000;
    s_n = 0;
    input_init();
}
} // namespace

uint32_t uptime_ms() {
    return s_now;
}

bool board_pressed(unsigned index) {
    return index < 4 && s_pressed[index];
}

uint16_t board_encoder(unsigned index) {
    return s_enc[index];
}

TEST(Input, Controls) {
    reset(false);

    /* A 15 ms bounce is shorter than the 20 ms debounce: no event. */
    s_pressed[BACK] = true;
    run(15);
    s_pressed[BACK] = false;
    run(50);
    ASSERT_TRUE(s_n == 0);

    /* A clean press: Back once, 20 ms after the first poll that sees it. */
    s_pressed[BACK] = true;
    run(20);
    ASSERT_TRUE(s_n == 0);
    run(1);
    ASSERT_TRUE(take(UI_EV_BACK) == 1);
    run(200); /* holding does not repeat */
    s_pressed[BACK] = false;
    run(50);
    ASSERT_TRUE(s_n == 0);

    /* Knob pushes: left -> Overview, right -> details. */
    s_pressed[LEFT_PUSH] = true;
    run(30);
    s_pressed[LEFT_PUSH] = false;
    s_pressed[RIGHT_PUSH] = true;
    run(30);
    s_pressed[RIGHT_PUSH] = false;
    run(30);
    ASSERT_TRUE(s_ev[0] == UI_EV_LEFT_PRESS && s_ev[1] == UI_EV_RIGHT_PRESS && s_n == 2);
    s_n = 0;

    /* Mark needs a 0.5 s hold after debounce: 400 ms gives nothing. */
    s_pressed[MARK] = true;
    run(400);
    s_pressed[MARK] = false;
    run(50);
    ASSERT_TRUE(s_n == 0);

    /* Held: Mark once 500 ms after the debounced press, not before, and only once. */
    s_pressed[MARK] = true;
    run(520);
    ASSERT_TRUE(s_n == 0);
    run(1);
    ASSERT_TRUE(take(UI_EV_MARK) == 1);
    run(2000);
    ASSERT_TRUE(s_n == 0);
    s_pressed[MARK] = false;
    run(50);

    /* Encoders: 4 counts per detent; partial detents accumulate. */
    s_enc[0] = 3;
    run(1);
    ASSERT_TRUE(s_n == 0);
    s_enc[0] = 4;
    run(1);
    ASSERT_TRUE(take(UI_EV_LEFT_CW) == 1);
    s_enc[0] = 0;
    run(1);
    ASSERT_TRUE(take(UI_EV_LEFT_CCW) == 1);
    s_enc[1] = 8; /* two detents in one read: one event per poll */
    run(1);
    ASSERT_TRUE(take(UI_EV_RIGHT_CW) == 2);
    s_enc[1] = 4;
    run(1);
    ASSERT_TRUE(take(UI_EV_RIGHT_CCW) == 1);

    /* The 16-bit counter wraps: 0 -> 65532 is one detent back, and forward again. */
    s_enc[0] = 65532;
    run(1);
    ASSERT_TRUE(take(UI_EV_LEFT_CCW) == 1);
    s_enc[0] = 0;
    run(1);
    ASSERT_TRUE(take(UI_EV_LEFT_CW) == 1);

    /* A switch held at power-up must be released first: no Mark. */
    reset(true);
    run(2000);
    ASSERT_TRUE(s_n == 0);
    s_pressed[MARK] = false;
    run(50);
    s_pressed[MARK] = true;
    run(521);
    ASSERT_TRUE(take(UI_EV_MARK) == 1);

    /* Bench key lines map to the same events. */
    ui_event_t ev;
    ASSERT_TRUE(input_parse_key_line("K,MARK", &ev) && ev == UI_EV_MARK);
    ASSERT_TRUE(input_parse_key_line("K,L-", &ev) && ev == UI_EV_LEFT_CCW);
    ASSERT_TRUE(!input_parse_key_line("K,X", &ev) && !input_parse_key_line("T,1", &ev));
}
