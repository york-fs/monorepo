#pragma once
#include <cstdint>

namespace hal::sdmmc {
// Number of 512-byte logical sectors. Reject cards that exceed the
// 32-bit FatFs LBA range or disagree with the negotiated addressing.
constexpr uint32_t sectors(unsigned format, uint32_t hi, uint32_t lo, bool block_addressed) {
    if (format == 1 && block_addressed) {
        const auto size = ((hi & 63u) << 16) | (lo >> 16);
        return size == 0x3fffff ? 0u : (size + 1) * 1024u;
    } else if (format == 0 && !block_addressed) {
        const unsigned shift = (hi >> 16) & 15;
        if (shift < 9 || shift > 11)
            return 0;
        const unsigned size = ((hi & 1023u) << 2) | (lo >> 30);
        const unsigned multiplier = (lo >> 15) & 7;
        return (size + 1) << (multiplier + 2 + shift - 9);
    } else {
        return 0;
    }
}
} // namespace hal::sdmmc
