#include "dma2d.hh"
#include "hal.hh"

namespace {
constexpr uint32_t k_all_flags = 0x3f;
constexpr uint32_t k_mode_blend = 2;  // memory to memory with blending, offsets in pixels
constexpr uint32_t k_format_a8 = 0x9; // foreground: A8
constexpr uint32_t k_format_rgb565 = 0x2;
constexpr uint32_t k_alpha_multiply = 2; // pixel alpha x ALPHA
constexpr uint32_t k_max_spins = 2000000;
} // namespace

bool dma2d_blend_a8(uint16_t *dst, uint32_t dst_stride_px, const uint8_t *src, uint32_t src_stride, uint32_t w,
                    uint32_t h, uint32_t rgb888, uint8_t opa) {
    if (w == 0 || h == 0 || w > 0x3fff || h > 0xffff || w > dst_stride_px || w > src_stride ||
        (DMA2D->CR & DMA2D_CR_START))
        return false;
    DMA2D->IFCR = k_all_flags;
    DMA2D->CR = k_mode_blend << DMA2D_CR_MODE_Pos;
    DMA2D->FGMAR = reinterpret_cast<uint32_t>(src);
    DMA2D->FGOR = src_stride - w;
    DMA2D->FGCOLR = rgb888 & 0xffffff;
    DMA2D->FGPFCCR = k_format_a8 | (k_alpha_multiply << DMA2D_FGPFCCR_AM_Pos) |
                     (static_cast<uint32_t>(opa) << DMA2D_FGPFCCR_ALPHA_Pos);
    DMA2D->BGMAR = reinterpret_cast<uint32_t>(dst);
    DMA2D->BGOR = dst_stride_px - w;
    DMA2D->BGPFCCR = k_format_rgb565;
    DMA2D->OMAR = reinterpret_cast<uint32_t>(dst);
    DMA2D->OOR = dst_stride_px - w;
    DMA2D->OPFCCR = k_format_rgb565;
    DMA2D->NLR = (w << DMA2D_NLR_PL_Pos) | h;
    hal::set(DMA2D->CR, DMA2D_CR_START);
    for (uint32_t spin = 0; DMA2D->CR & DMA2D_CR_START; ++spin) {
        if (spin > k_max_spins) {
            // Never expected: give up and let software redraw it. The abort
            // wait stays unbounded on purpose: until START clears the DMA2D
            // may still write to dst, so the caller must not draw there. If
            // it never clears, the watchdog resets the board, and the boot
            // animation (the only DMA2D user) is skipped after that reset.
            hal::set(DMA2D->CR, DMA2D_CR_ABORT);
            while (DMA2D->CR & DMA2D_CR_START) {
            }
            return false;
        }
    }
    if (DMA2D->ISR & (DMA2D_ISR_TEIF | DMA2D_ISR_CEIF)) {
        DMA2D->IFCR = k_all_flags;
        return false;
    }
    return true;
}
