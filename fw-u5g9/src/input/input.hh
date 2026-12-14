/* Encoders (TIM2 left, TIM3 right, quadrature) and push buttons -> UI events. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    UI_EV_LEFT_CW,
    UI_EV_LEFT_CCW,
    UI_EV_LEFT_PRESS, /* go to Overview */
    UI_EV_RIGHT_CW,
    UI_EV_RIGHT_CCW,
    UI_EV_RIGHT_PRESS, /* open details */
    UI_EV_BACK,        /* Button 1: leave details */
    UI_EV_MARK,        /* Button 2 held 0.5 s: timestamped observation */
} ui_event_t;

void input_init(void);

/* Call often from the main loop. Returns true and fills *ev for each event. */
bool input_poll(uint32_t now_ms, ui_event_t *ev);

/* Bench/test input from the PC link: "K,<name>" with name one of
 * L+ L- LP R+ R- RP BACK MARK. Returns true if the line was a valid key line. */
bool input_parse_key_line(const char *line, ui_event_t *ev);
