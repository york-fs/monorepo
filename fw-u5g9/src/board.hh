#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "hal/time.hh"

/* Portable board contract: implemented per board, no register access here. */

#ifdef __cplusplus
extern "C" {
#endif
uint32_t board_pwm_period(void);
void board_pwm_set(uint32_t compare);
void board_panel_enable(uint16_t *pixels);
void panel_swap(uint16_t *pixels);
bool board_pressed(unsigned index);
uint16_t board_encoder(unsigned index);
#ifdef __cplusplus
}
#endif
