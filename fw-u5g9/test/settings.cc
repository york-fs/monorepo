/* The monitor's settings record (settings.cc) against a fake flash page:
 * defaults, validation, the on-flash layout and failed saves. */
#include "settings.hh"
#include "cm_wire.h"
#include "hal/flash.hh"
#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>

/* Stands in for the linker symbol, which settings.cc declares const. */
extern "C" {
uint8_t _settings_start[FLASH_PAGE_BYTES]{};
}

namespace {
bool s_fail;
unsigned s_writes;

/* The record as it sits in flash, built independently of settings.cc:
 * magic "SET1", version 1, raw_can, CRC-32 of those 12 bytes, little-endian. */
void record(uint8_t out[16], uint32_t magic, uint32_t version, uint32_t raw_can, bool good_crc) {
    const uint32_t w[3] = {magic, version, raw_can};
    for (int i = 0; i < 12; i++)
        out[i] = static_cast<uint8_t>(w[i / 4] >> (8 * (i % 4)));
    uint32_t crc = cm_crc32(out, 12) ^ (good_crc ? 0u : 1u);
    for (int i = 0; i < 4; i++)
        out[12 + i] = static_cast<uint8_t>(crc >> (8 * i));
}

void put(uint32_t magic, uint32_t version, uint32_t raw_can, bool good_crc) {
    std::memset(_settings_start, 0xff, sizeof _settings_start);
    record(_settings_start, magic, version, raw_can, good_crc);
}
} // namespace

bool flash_write_page(const void *page, const uint32_t *words, unsigned quad_words) {
    EXPECT_TRUE(page == _settings_start && quad_words == 1);
    if (s_fail)
        return false;
    std::memset(_settings_start, 0xff, sizeof _settings_start);
    std::memcpy(_settings_start, words, quad_words * FLASH_QUAD_WORD);
    s_writes++;
    return true;
}

TEST(Settings, Record) {
    /* Erased page: defaults. */
    std::memset(_settings_start, 0xff, sizeof _settings_start);
    settings_load();
    ASSERT_TRUE(!settings_get()->raw_can_capture);

    /* Damaged or foreign records are ignored. */
    put(0x53455431u, 1, 1, false);
    settings_load();
    ASSERT_TRUE(!settings_get()->raw_can_capture);
    put(0x53455432u, 1, 1, true);
    settings_load();
    ASSERT_TRUE(!settings_get()->raw_can_capture);
    put(0x53455431u, 2, 1, true);
    settings_load();
    ASSERT_TRUE(!settings_get()->raw_can_capture);

    /* A valid record, as the board already stores it, loads. */
    put(0x53455431u, 1, 1, true);
    settings_load();
    ASSERT_TRUE(settings_get()->raw_can_capture);

    /* A failed save leaves both RAM and flash as they were. */
    uint8_t before[16];
    std::memcpy(before, _settings_start, 16);
    s_fail = true;
    ASSERT_TRUE(!settings_set_raw_can(false));
    ASSERT_TRUE(settings_get()->raw_can_capture && std::memcmp(before, _settings_start, 16) == 0);
    s_fail = false;

    /* A save writes the same layout, and a reload reads it back. */
    uint8_t want[16];
    ASSERT_TRUE(settings_set_raw_can(false) && !settings_get()->raw_can_capture && s_writes == 1);
    record(want, 0x53455431u, 1, 0, true);
    ASSERT_TRUE(std::memcmp(want, _settings_start, 16) == 0);
    ASSERT_TRUE(settings_set_raw_can(true) && s_writes == 2);
    record(want, 0x53455431u, 1, 1, true);
    ASSERT_TRUE(std::memcmp(want, _settings_start, 16) == 0);
    settings_load();
    ASSERT_TRUE(settings_get()->raw_can_capture);
}
