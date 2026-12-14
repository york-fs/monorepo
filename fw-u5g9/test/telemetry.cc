/* Shared C model and wire format: segment frame decoding, quality expiry,
 * bad frames, the Elcon status, CRC-32 and the J1 snapshot. */
#include "cm_derived.h"
#include "cm_wire.h"
#include <cstdio>
#include <cstring>

#include <gtest/gtest.h>

TEST(Telemetry, WireAndDerived) {
    cm_model_t model;
    cm_model_init(&model);
    cm_segment_t *a = &model.seg[0];
    cm_frame_t f = {.id = 0x25103,
                    .ext = true,
                    .dlc = 8,
                    .data = {0x0f, 0xa0, 0xff, 0xff, 0x0f, 0xaa, 0x0f, 0xab},
                    .t_ms = UINT32_MAX - 100};
    ASSERT_TRUE(cm_model_apply(&model, &f));
    ASSERT_TRUE(a->cell_mv[0] == 4000 && a->cell_mv[1] == CM_MV_NONE);
    ASSERT_TRUE(cm_quality(&a->volt_rx[0], 1399, CM_TIMEOUT_SEGMENT_MS) == CM_Q_FRESH);
    f.id |= 1u << 18;
    f.t_ms = 1400;
    ASSERT_TRUE(cm_model_apply(&model, &f));
    ASSERT_TRUE(cm_quality(&a->volt_rx[0], 1400, CM_TIMEOUT_SEGMENT_MS) == CM_Q_STALE);
    ASSERT_TRUE(cm_quality(&a->volt_rx[1], 1400, CM_TIMEOUT_SEGMENT_MS) == CM_Q_FRESH);
    ASSERT_TRUE(cm_quality(&a->volt_rx[2], 1400, CM_TIMEOUT_SEGMENT_MS) == CM_Q_MISSING);
    f.dlc = 7;
    ASSERT_TRUE(!cm_model_apply(&model, &f));
    f.ext = false;
    ASSERT_TRUE(!cm_model_apply(&model, &f));
    ASSERT_TRUE(model.frames_bad_len == 1 && model.frames_std_id == 1);

    f = cm_frame_t{.id = 0x18ff50e5, .ext = true, .dlc = 5, .data = {0x0b, 0x51, 0, 24, 0xe1}, .t_ms = 1400};
    ASSERT_TRUE(cm_model_apply(&model, &f));
    ASSERT_TRUE(model.elcon_out_dv == 2897 && model.elcon_out_da == 24 && model.elcon_flags == 1);
    ASSERT_TRUE(cm_crc32("123456789", 9) == 0xcbf43926u);
    cm_wire_status_t status{};
    status.can_bitrate = 250000;
    status.replay = true;
    char line[3072] = {0}, prefix[13];
    const size_t n = cm_wire_snapshot(&model, 1400, &status, line, sizeof line);
    ASSERT_TRUE(n > 12 && n < sizeof line && line[n - 1] == '\n');
    snprintf(prefix, sizeof prefix, "J1,%08lX,", (unsigned long)cm_crc32(line + 12, n - 13));
    ASSERT_TRUE(memcmp(prefix, line, 12) == 0);
    ASSERT_TRUE(strstr(line, "\"src\":\"replay\"") && strstr(line, "\"elc\":[2,0,2897,24,1]"));
    ASSERT_TRUE(cm_wire_snapshot(&model, 1400, &status, line, 30) == 0);
}

TEST(Telemetry, CartRelayWirePositions) {
    ASSERT_EQ(CM_CART_RELAY_COUNT, 3u);
    EXPECT_EQ(cm_cart_relays[0], 2);
    EXPECT_EQ(cm_cart_relays[1], 3);
    EXPECT_EQ(cm_cart_relays[2], 1);
    EXPECT_STREQ(cm_pre_relay_name(2), "AIR+");
    EXPECT_STREQ(cm_pre_relay_name(3), "AIR-");
    EXPECT_STREQ(cm_pre_relay_name(1), "Precharge");
    EXPECT_EQ(CM_PRE_FAULT_MASK & 0x0fu, 0x0eu);
    EXPECT_EQ(CM_CART_PRE_FLAGS & 1u, 0u);
    EXPECT_EQ(CM_PRE_FAULT_MASK & (1u << CM_PF_WAITING_TS_VOLTAGE), 0u);
}
