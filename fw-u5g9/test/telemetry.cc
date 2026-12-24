/* Shared C model and wire format: segment frame decoding, quality expiry,
 * bad frames, the Elcon status, CRC-32 and the J1 snapshot. */
#include "cm_derived.h"
#include "cm_wire.h"
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <initializer_list>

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
    status.fw_version = "1.2.3";
    char line[3072] = {0}, prefix[13];
    const size_t n = cm_wire_snapshot(&model, 1400, &status, line, sizeof line);
    ASSERT_TRUE(n > 12 && n < sizeof line && line[n - 1] == '\n');
    snprintf(prefix, sizeof prefix, "J1,%08lX,", (unsigned long)cm_crc32(line + 12, n - 13));
    ASSERT_TRUE(memcmp(prefix, line, 12) == 0);
    ASSERT_TRUE(strstr(line, "\"src\":\"replay\"") && strstr(line, "\"elc\":[2,0,2897,24,1]"));
    ASSERT_TRUE(strstr(line, ",\"pf\":0,\"fw\":\"1.2.3\"}\n"));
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

namespace {
constexpr uint16_t bit(unsigned flag) {
    return static_cast<uint16_t>(1u << flag);
}
void apply(cm_model_t &m, uint32_t id, uint32_t t_ms, std::initializer_list<uint8_t> data) {
    cm_frame_t f{.id = id, .ext = true, .dlc = 8, .data = {}, .t_ms = t_ms};
    std::copy(data.begin(), data.end(), f.data);
    ASSERT_TRUE(cm_model_apply(&m, &f));
}
void precharge(cm_model_t &m, uint32_t t_ms, uint16_t flags) {
    apply(m, 0x04020004, t_ms, {1, 0x20, 1, 0x20, uint8_t(flags >> 8), uint8_t(flags), 0x0c, CM_PRE_PRECHECK});
}
} // namespace

/* What precharge.cc sends while the BMS charge heartbeat holds the AIRs closed:
 * the state machine stays in Precheck and flags the closed AIRs and the pack
 * voltage. That is a normal charge, not a fault. */
TEST(Telemetry, PrechargeFaultsWhileCharging) {
    constexpr uint16_t charging = bit(CM_PF_RESERVED_0) | bit(CM_PF_AIR_POS_CLOSED) | bit(CM_PF_AIR_NEG_CLOSED) |
                                  bit(CM_PF_PRECHARGE_SAMPLE_VOLTAGE) | bit(CM_PF_WAITING_TS_VOLTAGE);
    constexpr uint16_t welded =
        bit(CM_PF_AIR_POS_CLOSED) | bit(CM_PF_AIR_NEG_CLOSED) | bit(CM_PF_PRECHARGE_SAMPLE_VOLTAGE);
    constexpr uint32_t k_charge_id = 0x14020303;
    cm_model_t m;
    cm_model_init(&m);

    /* The same flags without a charge are welded AIRs. */
    precharge(m, 1000, charging);
    EXPECT_EQ(cm_pre_faults(&m, 1000), welded);

    for (const uint8_t state : {CM_CHARGE_CC, CM_CHARGE_CV}) {
        apply(m, k_charge_id, 1000, {state});
        EXPECT_EQ(cm_pre_faults(&m, 1000), 0);
    }
    /* Every other fault still shows during a charge. */
    precharge(m, 1100, charging | bit(CM_PF_PRECHARGE_CLOSED));
    EXPECT_EQ(cm_pre_faults(&m, 1100), bit(CM_PF_PRECHARGE_CLOSED));

    /* Complete stops the heartbeat: the AIRs get the grace period to open, and
     * Complete frames don't extend it. */
    apply(m, k_charge_id, 5900, {CM_CHARGE_COMPLETE});
    precharge(m, 6000, charging);
    EXPECT_EQ(cm_pre_faults(&m, 6000), 0);
    apply(m, k_charge_id, 6050, {CM_CHARGE_COMPLETE});
    EXPECT_EQ(cm_pre_faults(&m, 6050), welded);

    /* Unknown while the precharge status isn't fresh. */
    EXPECT_EQ(cm_pre_faults(&m, 6000 + CM_TIMEOUT_FAST_MS + 1), 0);
}
