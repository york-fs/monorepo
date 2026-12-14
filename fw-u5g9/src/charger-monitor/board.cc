#include "board.hh"
#include "app.hh"
#include "hal/gpio.hh"
#include "hal/ltdc.hh"
#include "hal/timer.hh"
#include "hal/uart.hh"
#include "link_uart.hh"

namespace {
volatile uint32_t s_ms;

void configure_pins() {
    using namespace hal::gpio;
    hal::enable(RCC->AHB2ENR1, RCC_AHB2ENR1_GPIOAEN | RCC_AHB2ENR1_GPIOBEN | RCC_AHB2ENR1_GPIOCEN |
                                   RCC_AHB2ENR1_GPIODEN | RCC_AHB2ENR1_GPIOEEN | RCC_AHB2ENR1_GPIOHEN);
    GPIOH->BSRR = 1u << (16 + 9);
    GPIOB->BSRR = 1u << (16 + 9);
    configure(GPIOH, 1u << 9, Mode::Output, 0, Pull::Down); // ESP32 reset
    configure(GPIOB, 1u << 9, Mode::Output);                // DISP
    configure(GPIOA, 0x0600, Mode::Alternate, 7);           // USART1
    configure(GPIOA, 0x0003, Mode::Alternate, 1);           // TIM2
    configure(GPIOA, 0x00c0, Mode::Alternate, 2);           // TIM3
    configure(GPIOA, 0x0104, Mode::Input, 0, Pull::Up);
    configure(GPIOC, 0x000f, Mode::Input);
    configure(GPIOC, 0x0040, Mode::Alternate, 3); // TIM8 CH1
    configure(GPIOE, 0xfffd, Mode::Alternate, 8); // LTDC
    configure(GPIOD, 0xff4b, Mode::Alternate, 8);
    configure(GPIOB, 0x0004, Mode::Alternate, 8);
    configure(GPIOC, 0x1f00, Mode::Alternate, 12, Pull::None, true); // SDMMC
    configure(GPIOD, 0x0004, Mode::Alternate, 12, Pull::None, true);
    // PH14 RX only. PH13 stays pulled high (recessive), never connected to CAN TX.
    configure(GPIOH, 1u << 13, Mode::Input, 0, Pull::Up);
    configure(GPIOH, 1u << 14, Mode::Alternate, 9);
}
} // namespace

// The executable's single tick owner: hal/time.h. Started in app_main.
extern "C" void SysTick_Handler() {
    s_ms = s_ms + 1;
}
uint32_t uptime_ms() {
    return s_ms;
}

bool board_pressed(unsigned index) {
    switch (index) {
    case 0:
        return !(GPIOA->IDR & (1u << 2));
    case 1:
        return !(GPIOA->IDR & (1u << 8));
    case 2:
        return !(GPIOC->IDR & 1u);
    case 3:
        return !(GPIOC->IDR & 2u);
    default:
        return false;
    }
}

uint16_t board_encoder(unsigned index) {
    return static_cast<uint16_t>((index ? TIM3 : TIM2)->CNT);
}

void board_link_start() {
    hal::uart::init(USART1, SystemCoreClock, 921600);
    hal::irq_enable(USART1_IRQn, 0);
}
int board_link_receive() {
    return hal::uart::receive(USART1);
}
bool board_link_transmit(uint8_t byte) {
    return hal::uart::transmit(USART1, byte);
}
void board_link_tx_interrupt(bool on) {
    hal::uart::tx_interrupt(USART1, on);
}
extern "C" void USART1_IRQHandler() {
    link_uart_irq();
}

uint32_t board_pwm_period() {
    return TIM8->ARR + 1u;
}
void board_pwm_set(uint32_t compare) {
    TIM8->CCR1 = compare;
}

void board_panel_enable(uint16_t *pixels) {
    hal::ltdc::init(pixels);
    GPIOB->BSRR = 1u << 9;
}
void panel_swap(uint16_t *pixels) {
    hal::ltdc::swap(pixels);
}

void app_main() {
    hal::clock_init();
    SysTick_Config(SystemCoreClock / 1000);
    configure_pins();
    hal::enable(RCC->AHB1ENR, RCC_AHB1ENR_DMA2DEN);
    hal::enable(RCC->APB1ENR1, RCC_APB1ENR1_TIM2EN | RCC_APB1ENR1_TIM3EN);
    hal::enable(RCC->APB2ENR, RCC_APB2ENR_TIM8EN | RCC_APB2ENR_LTDCEN | RCC_APB2ENR_USART1EN);
    hal::enable(RCC->APB3ENR, RCC_APB3ENR_RTCAPBEN);
    hal::timer::encoder(TIM2);
    hal::timer::encoder(TIM3);
    hal::timer::pwm_ch1(TIM8, 8000);
    app_init();
    for (;;)
        app_poll();
}
