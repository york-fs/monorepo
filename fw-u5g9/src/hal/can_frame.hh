#pragma once
#include <cstdint>

namespace hal::fdcan {
struct Frame {
    uint32_t id;
    bool extended;
    uint8_t length;
    uint8_t data[8];
};

// Decode one classic frame from a U5 FDCAN RX FIFO element.
inline Frame decode(volatile const uint32_t *ram) {
    Frame frame{};
    const auto id = ram[0];
    const unsigned dlc = (ram[1] >> 16) & 15;
    frame.extended = (id & (1u << 30)) != 0;
    frame.id = frame.extended ? id & 0x1fffffffu : (id >> 18) & 0x7ffu;
    frame.length = static_cast<uint8_t>(dlc > 8 ? 8 : dlc);
    for (unsigned i = 0; i < 2; ++i) {
        const uint32_t word = ram[2 + i];
        for (unsigned j = 0; j < 4; ++j)
            frame.data[4 * i + j] = 4 * i + j < frame.length ? static_cast<uint8_t>(word >> (8 * j)) : 0;
    }
    return frame;
}
} // namespace hal::fdcan
