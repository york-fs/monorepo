#include "settings.hh"

#include <cstdint>
#include <cstring>

#include "cm_wire.h"
#include "hal/flash.hh"

/* The final 8 KiB flash page, reserved by the linker script. */
extern "C" const uint8_t _settings_start[];

namespace {
constexpr uint32_t k_magic = 0x53455431u; // "SET1"
constexpr uint32_t k_version = 1u;

/* One flash quad-word (16 bytes), the U5's smallest program unit. */
struct Stored {
    uint32_t magic;
    uint32_t version;
    uint32_t raw_can;
    uint32_t crc; // CRC-32 of the first 12 bytes
};
static_assert(sizeof(Stored) == 16);

settings_t s_settings{}; // defaults: all false

bool save(bool raw_can) {
    Stored st{k_magic, k_version, raw_can ? 1u : 0u, 0u};
    st.crc = cm_crc32(&st, 12);

    uint32_t words[4];
    std::memcpy(words, &st, sizeof(words));
    return flash_write_page(_settings_start, words, 1);
}
} // namespace

void settings_load(void) {
    Stored st{};
    std::memcpy(&st, _settings_start, sizeof(st));
    if (st.magic == k_magic && st.version == k_version && st.crc == cm_crc32(&st, 12))
        s_settings.raw_can_capture = st.raw_can != 0u;
}

const settings_t *settings_get(void) {
    return &s_settings;
}

bool settings_set_raw_can(bool on) {
    /* RAM follows flash: a failed save leaves the setting as it was stored. */
    if (!save(on))
        return false;
    s_settings.raw_can_capture = on;
    return true;
}
