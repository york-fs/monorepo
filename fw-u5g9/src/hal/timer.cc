#include "timer.hh"

void hal::timer::encoder(TIM_TypeDef *timer) {
    timer->ARR = 65535;
    timer->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;
    timer->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 | (10u << TIM_CCMR1_IC1F_Pos) | (10u << TIM_CCMR1_IC2F_Pos);
    timer->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    timer->EGR = TIM_EGR_UG;
    timer->CR1 = TIM_CR1_CEN;
}

void hal::timer::pwm_ch1(TIM_TypeDef *timer, unsigned period) {
    timer->ARR = period - 1;
    timer->CCR1 = 0;
    timer->CCMR1 = TIM_CCMR1_OC1PE | (6u << TIM_CCMR1_OC1M_Pos);
    timer->CCER = TIM_CCER_CC1E;
    timer->BDTR = TIM_BDTR_MOE;
    timer->EGR = TIM_EGR_UG;
    timer->CR1 = TIM_CR1_CEN;
}
