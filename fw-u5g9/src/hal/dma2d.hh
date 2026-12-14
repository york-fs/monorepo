/* DMA2D blending, for C callers without the device header. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
/* Blends an A8 coverage map, recoloured (0xRRGGBB) at opacity opa, onto an
 * RGB565 area in place, and waits until the transfer is done. False if the
 * DMA2D refused the job (size, busy, transfer or configuration error, or a
 * transfer that had to be aborted): the caller then draws it in software.
 * Never returns while the DMA2D may still write to dst. */
bool dma2d_blend_a8(uint16_t *dst, uint32_t dst_stride_px, const uint8_t *src, uint32_t src_stride, uint32_t w,
                    uint32_t h, uint32_t rgb888, uint8_t opa);
#ifdef __cplusplus
}
#endif
