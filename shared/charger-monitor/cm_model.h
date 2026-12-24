/*
 * Charger monitor live data model.
 *
 * Decodes the passive CAN traffic from the BMS master and the precharge board
 * and keeps the latest value of every message group with its own receive time.
 * Pure C with no HAL dependency, so the same file builds on the STM32 and on a
 * host for tests.
 *
 * Source of truth for every layout below (checked at 003fed1):
 * fw-f103/src/hal/can.hh, fw-f103/src/bms/can_messages.*,
 * fw-f103/src/precharge/can_messages.*, fw-f103/src/node_status.*.
 * All multi-byte fields are big-endian.
 */
#ifndef CM_MODEL_H
#define CM_MODEL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- CAN identifier layout (29-bit extended) ------------------------------
 * priority[28:26] | sub_id[25:18] | packet_id[17:8] | source node[7:0]      */
#define CM_ID_PRIORITY(id) (((id) >> 26) & 0x7u)
#define CM_ID_SUB(id)      (((id) >> 18) & 0xFFu)
#define CM_ID_PACKET(id)   (((id) >> 8) & 0x3FFu)
#define CM_ID_NODE(id)     ((id) & 0xFFu)

/* Source node IDs (monorepo src/config.hh). */
#define CM_NODE_BMS       0x03u
#define CM_NODE_PRECHARGE 0x04u
#define CM_NODE_ELCON     0xE5u /* Elcon HK-J-440-10 charger (fw-f103/src/bms/elcon.hh) */

/* Packet IDs. */
#define CM_PKT_NODE_STATUS_1   0x100u /* any node: CAN rx/tx counts */
#define CM_PKT_NODE_STATUS_2   0x101u /* any node: lost rx/tx counts */
#define CM_PKT_NODE_STATUS_3   0x102u /* any node: uptime, MCU temp */
#define CM_PKT_BMS_STATUS      0x200u /* node 0x03 */
#define CM_PKT_BMS_CURRENT     0x201u
#define CM_PKT_BMS_SUMMARY     0x202u
#define CM_PKT_BMS_CHARGING    0x203u
#define CM_PKT_SEG_SUMMARY     0x250u
#define CM_PKT_SEG_VOLTAGE     0x251u
#define CM_PKT_SEG_TEMPERATURE 0x252u
#define CM_PKT_PRE_STATUS      0x200u /* node 0x04 */
#define CM_PKT_ELCON_STATUS    0x350u /* node 0xE5: full ID 0x18FF50E5, about once a second */

/* ---- Pack geometry ------------------------------------------------------- */
#define CM_SEG_SLOTS          10 /* BMS k_max_segment_count: slots sent on CAN */
#define CM_SEG_CELLS          16 /* bms::k_cell_count */
#define CM_SEG_THERMS         24 /* bms::k_thermistor_count */
#define CM_SEG_BAL_THERMS     4  /* bms::k_balance_thermistor_count, channels 0-3 */
#define CM_SEG_VOLT_GROUPS    4  /* 4 cells per 0x251 frame */
#define CM_SEG_TEMP_GROUPS    3  /* 8 thermistors per 0x252 frame */

/* Sentinels the BMS sends for an absent reading. */
#define CM_MV_NONE   0xFFFFu
#define CM_TEMP_NONE INT8_MIN

/* ---- Enumerations (bit = enum ordinal in the monorepo) ------------------- */
enum cm_bms_master_flag {
    CM_MF_CAN_OFFLINE, CM_MF_NO_CONFIG, CM_MF_DEADLINE_OVERRUN, CM_MF_BAD_REFERENCE,
    CM_MF_OVERTEMPERATURE, CM_MF_BAD_CURRENT_SENSOR, CM_MF_OVERCURRENT_THRESHOLD,
    CM_MF_OVERCURRENT_MEASURED, CM_MF_SEGMENT_ERROR, CM_MF_BAD_SEGMENT_COUNT, CM_MF_BAD_EEPROM,
    CM_MF_COUNT
};

enum cm_bms_segment_flag {
    CM_SF_DISCONNECTED, CM_SF_BAD_CELL_COUNT, CM_SF_BAD_THERMISTOR_COUNT, CM_SF_BAD_RAIL_VOLTAGE,
    CM_SF_UNRELIABLE_COMMUNICATION, CM_SF_UNRELIABLE_MEASUREMENT, CM_SF_UNDERVOLTAGE,
    CM_SF_OVERVOLTAGE, CM_SF_UNDERTEMPERATURE, CM_SF_OVERTEMPERATURE, CM_SF_BALANCER_OVERTEMPERATURE,
    CM_SF_COUNT
};

enum cm_charge_state { CM_CHARGE_CC = 0, CM_CHARGE_CV = 1, CM_CHARGE_COMPLETE = 2 };

/* Wire bit positions are fixed. Bit 0 in both precharge fields is unused on the cart. */
enum cm_pre_relay { CM_RELAY_PRECHARGE = 1, CM_RELAY_AIR_POS = 2, CM_RELAY_AIR_NEG = 3 };
#define CM_CART_RELAY_COUNT 3u
#define CM_CART_RELAY_MASK 0x0Eu
#define CM_CART_PRE_FLAGS 0xFFFEu
extern const uint8_t cm_cart_relays[CM_CART_RELAY_COUNT];

enum cm_pre_state {
    CM_PRE_LED_CHECK, CM_PRE_PRECHECK, CM_PRE_STANDBY, CM_PRE_PRECHARGE, CM_PRE_PRECHARGE_HOLD,
    CM_PRE_ACTIVE, CM_PRE_STATE_COUNT
};

enum cm_pre_flag {
    CM_PF_RESERVED_0, CM_PF_PRECHARGE_CLOSED, CM_PF_AIR_POS_CLOSED, CM_PF_AIR_NEG_CLOSED,
    CM_PF_PRECHARGE_SAMPLE_VOLTAGE, CM_PF_WAITING_TS_VOLTAGE, CM_PF_WAITING_ACTIVATION,
    CM_PF_SHUTDOWN_OPEN, CM_PF_PRECHARGE_OPEN, CM_PF_AIR_POS_OPEN, CM_PF_AIR_NEG_OPEN,
    CM_PF_DEACTIVATION, CM_PF_SLOW_DEVIATION, CM_PF_FAST_DEVIATION, CM_PF_RATE_LIMIT,
    CM_PF_COUNT
};
/* Exclude reserved bit 0 and status bits 5, 6, 11 and 14. Use cm_pre_faults(). */
#define CM_PRE_FAULT_MASK 0x379Eu
/* While charging, the BMS charge heartbeat closes both AIRs but the precharge
 * state machine stays in Precheck, so it reports the closed AIRs and the pack
 * voltage behind the precharge resistor as errors (precharge.cc). The AIRs open
 * 2.5 s after the last heartbeat; the rest of the grace covers the discharge. */
#define CM_PRE_CHARGING_FLAGS \
    ((1u << CM_PF_AIR_POS_CLOSED) | (1u << CM_PF_AIR_NEG_CLOSED) | (1u << CM_PF_PRECHARGE_SAMPLE_VOLTAGE))
#define CM_PRE_CHARGING_GRACE_MS 5000u

/* Elcon status byte (monorepo elcon::Status, Elcon CAN protocol byte 4). */
enum cm_elcon_flag {
    CM_EF_HARDWARE_FAILURE, CM_EF_OVERTEMPERATURE, CM_EF_INPUT_VOLTAGE, CM_EF_BATTERY_NOT_DETECTED,
    CM_EF_COMM_TIMEOUT, CM_EF_COUNT
};
/* Charger-reported faults. Battery not detected and communication timeout are
 * normal while not charging (the BMS ignores them too), so they are notes. */
#define CM_ELCON_FAULT_MASK 0x07u

/* ---- Freshness ------------------------------------------------------------
 * Every message group carries its own receive record. A group is MISSING until
 * its first frame, FRESH while younger than its timeout and STALE after that.
 * One fresh group says nothing about any other group. */
typedef struct {
    uint32_t last_ms; /* receive time of the latest frame */
    uint32_t count;   /* frames accepted since boot */
} cm_rx_t;

typedef enum { CM_Q_MISSING, CM_Q_STALE, CM_Q_FRESH } cm_quality_t;

/* Timeouts in ms. The BMS sends one segment slot per 50 ms across 10 slots,
 * so each segment group repeats every 500 ms. */
#define CM_TIMEOUT_FAST_MS     250u  /* 20 ms and 50 ms groups */
#define CM_TIMEOUT_SEGMENT_MS  1500u /* 500 ms groups */
#define CM_TIMEOUT_CHARGE_MS   3000u /* ~1 s, only while the BMS is in charge mode */
#define CM_TIMEOUT_NODE_MS     3000u
#define CM_TIMEOUT_ELCON_MS    3000u /* charger status every ~1 s */

cm_quality_t cm_quality(const cm_rx_t *rx, uint32_t now_ms, uint32_t timeout_ms);
uint32_t cm_age_ms(const cm_rx_t *rx, uint32_t now_ms);

/* ---- Model --------------------------------------------------------------- */
typedef struct {
    cm_rx_t rx1, rx2, rx3;
    uint32_t can_rx_count, can_tx_count, can_lost_rx, can_lost_tx;
    uint32_t uptime_ms;
    int8_t mcu_temp_c;
} cm_node_status_t;

typedef struct {
    cm_rx_t summary_rx;
    uint16_t flags;          /* enum cm_bms_segment_flag bits */
    uint16_t degraded;       /* bit n = cell n voltage degraded */
    uint16_t balance;        /* bit n = cell n balancer on */
    uint16_t max_correction;
    cm_rx_t volt_rx[CM_SEG_VOLT_GROUPS];
    uint16_t cell_mv[CM_SEG_CELLS];     /* CM_MV_NONE = absent */
    cm_rx_t temp_rx[CM_SEG_TEMP_GROUPS];
    int8_t therm_c[CM_SEG_THERMS];      /* CM_TEMP_NONE = absent; 0-3 are balancer */
} cm_segment_t;

typedef struct {
    /* BMS master, node 0x03 */
    cm_rx_t bms_status_rx;
    uint16_t bms_flags; /* enum cm_bms_master_flag bits */
    uint32_t bms_i2c_errors;

    cm_rx_t bms_current_rx;
    int32_t current_pos_ma; /* HV+ sensor, sign convention unconfirmed */
    int32_t current_neg_ma; /* HV- sensor, sign convention unconfirmed */

    cm_rx_t bms_summary_rx;
    uint16_t min_cell_mv, max_cell_mv; /* min > max means no valid cell */
    int8_t min_temp_c, max_temp_c;     /* min > max means no valid sensor */

    cm_rx_t bms_charge_rx;
    uint8_t charge_state; /* enum cm_charge_state */
    cm_rx_t bms_charging_rx; /* the latest 0x203 in CC or CV */

    cm_segment_t seg[CM_SEG_SLOTS];
    cm_node_status_t bms_node;

    /* Precharge, node 0x04 */
    cm_rx_t pre_rx;
    uint16_t pre_precharge_v; /* integer volts per precharge.cc convert_voltage */
    uint16_t pre_tractive_v;
    uint16_t pre_flags;  /* enum cm_pre_flag bits */
    uint8_t pre_relays;  /* enum cm_pre_relay bits, 1 = closed */
    uint8_t pre_state;   /* enum cm_pre_state */
    cm_node_status_t pre_node;

    /* Elcon charger, node 0xE5: its status frame is also its heartbeat */
    cm_rx_t elcon_rx;
    uint16_t elcon_out_dv; /* output voltage, 0.1 V */
    uint16_t elcon_out_da; /* output current, 0.1 A */
    uint8_t elcon_flags;   /* enum cm_elcon_flag bits */

    /* Decoder bookkeeping */
    uint32_t frames_total;
    uint32_t frames_decoded;
    uint32_t frames_other;   /* well-formed but not a message we decode */
    uint32_t frames_bad_len; /* known message with too few data bytes */
    uint32_t frames_std_id;  /* 11-bit frames, not used by the monorepo */
} cm_model_t;

typedef struct {
    uint32_t id;
    bool ext;
    uint8_t dlc;
    uint8_t data[8];
    uint32_t t_ms;
} cm_frame_t;

void cm_model_init(cm_model_t *m);

/* Apply one received frame. Returns true when it updated the model. */
bool cm_model_apply(cm_model_t *m, const cm_frame_t *f);

/* Names for display and logs. */
const char *cm_bms_master_flag_name(unsigned bit);
const char *cm_bms_segment_flag_name(unsigned bit);
const char *cm_pre_flag_name(unsigned bit);
const char *cm_pre_state_name(unsigned state);
const char *cm_pre_relay_name(unsigned relay);
const char *cm_charge_state_name(unsigned state);
const char *cm_elcon_flag_name(unsigned bit);

#ifdef __cplusplus
}
#endif

#endif
