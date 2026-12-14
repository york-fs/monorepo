#pragma once
#include "hal.hh"
namespace hal::timer {
void encoder(TIM_TypeDef *timer);
void pwm_ch1(TIM_TypeDef *timer, unsigned period);
} // namespace hal::timer
