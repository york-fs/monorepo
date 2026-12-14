#include "hal/can_frame.hh"
#include "hal/sd_capacity.hh"
#include <gtest/gtest.h>

using hal::sdmmc::sectors;
static_assert(sectors(1, 0, 0x3fff0000, true) == 16777216); // 8 GiB SDHC
static_assert(sectors(1, 1, 0, true) == 65537u * 1024u);
static_assert(sectors(0, (9u << 16) | 255u, (3u << 30) | (7u << 15), false) == 524288);
static_assert(sectors(0, 0, 0, false) == 0);
static_assert(sectors(1, 0, 0, false) == 0);
static_assert(sectors(2, 0, 0, true) == 0);
static_assert(sectors(1, 63, 0xffff0000, true) == 0);

TEST(Drivers, Decoding) {
    const uint32_t small[] = {0x345u << 18, 3u << 16, 0x44332211, 0x88776655};
    const auto a = hal::fdcan::decode(small);
    ASSERT_TRUE(!a.extended && a.id == 0x345 && a.length == 3);
    ASSERT_TRUE(a.data[0] == 0x11 && a.data[2] == 0x33 && a.data[3] == 0 && a.data[7] == 0);
    const uint32_t full[] = {(1u << 30) | 0x18ff50e5, 15u << 16, 0x44332211, 0x88776655};
    const auto b = hal::fdcan::decode(full);
    ASSERT_TRUE(b.extended && b.id == 0x18ff50e5 && b.length == 8 && b.data[7] == 0x88);
}
