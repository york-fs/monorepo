#include "ltdc.hh"

// Validated Ampire 800x480 panel timing at 30 MHz. The accumulated
// fields are inclusive, including sync and back porch.
void hal::ltdc::init(uint16_t *pixels) {
    LTDC->GCR = LTDC_GCR_DEPOL;
    LTDC->SSCR = (3u << 16) | 2u;
    LTDC->BPCR = (7u << 16) | 15u;
    LTDC->AWCR = (807u << 16) | 495u;
    LTDC->TWCR = (927u << 16) | 508u;
    LTDC->BCCR = 0;
    auto layer = LTDC_Layer1;
    layer->WHPCR = (807u << 16) | 8u;
    layer->WVPCR = (495u << 16) | 16u;
    layer->PFCR = 2; // RGB565
    layer->CACR = 255;
    layer->BFCR = 0x607;
    layer->CFBAR = reinterpret_cast<uint32_t>(pixels);
    layer->CFBLR = (1600u << 16) | 1603u;
    layer->CFBLNR = 480;
    layer->CR = LTDC_LxCR_LEN;
    LTDC->SRCR = LTDC_SRCR_IMR;
    set(LTDC->GCR, LTDC_GCR_LTDCEN);
}

void hal::ltdc::swap(uint16_t *pixels) {
    __DSB();
    LTDC_Layer1->CFBAR = reinterpret_cast<uint32_t>(pixels);
    LTDC->SRCR = LTDC_SRCR_VBR;
}

bool ltdc_reload_pending() {
    return LTDC->SRCR & LTDC_SRCR_VBR;
}

bool ltdc_wait_reload(uint32_t timeout_ms) {
    return hal::wait(LTDC->SRCR, LTDC_SRCR_VBR, 0, timeout_ms);
}
