#include "cm_model.h"

#include <string.h>

static uint16_t be16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
static uint32_t be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static void touch(cm_rx_t *rx, uint32_t t_ms)
{
    rx->last_ms = t_ms;
    rx->count++;
}

uint32_t cm_age_ms(const cm_rx_t *rx, uint32_t now_ms) { return now_ms - rx->last_ms; }

cm_quality_t cm_quality(const cm_rx_t *rx, uint32_t now_ms, uint32_t timeout_ms)
{
    if (rx->count == 0)
        return CM_Q_MISSING;
    return cm_age_ms(rx, now_ms) <= timeout_ms ? CM_Q_FRESH : CM_Q_STALE;
}

void cm_model_init(cm_model_t *m)
{
    memset(m, 0, sizeof(*m));
    for (int s = 0; s < CM_SEG_SLOTS; s++) {
        for (int c = 0; c < CM_SEG_CELLS; c++)
            m->seg[s].cell_mv[c] = CM_MV_NONE;
        for (int t = 0; t < CM_SEG_THERMS; t++)
            m->seg[s].therm_c[t] = CM_TEMP_NONE;
    }
}

static bool apply_node_status(cm_node_status_t *n, uint32_t packet, const cm_frame_t *f)
{
    switch (packet) {
    case CM_PKT_NODE_STATUS_1:
        if (f->dlc < 8) return false;
        n->can_rx_count = be32(&f->data[0]);
        n->can_tx_count = be32(&f->data[4]);
        touch(&n->rx1, f->t_ms);
        return true;
    case CM_PKT_NODE_STATUS_2:
        if (f->dlc < 8) return false;
        n->can_lost_rx = be32(&f->data[0]);
        n->can_lost_tx = be32(&f->data[4]);
        touch(&n->rx2, f->t_ms);
        return true;
    case CM_PKT_NODE_STATUS_3:
        if (f->dlc < 5) return false;
        n->uptime_ms = be32(&f->data[0]);
        n->mcu_temp_c = (int8_t)f->data[4];
        touch(&n->rx3, f->t_ms);
        return true;
    default:
        return false;
    }
}

/* Minimum data length of each decoded message, or 0 if not one we decode. */
static uint8_t needed_len(uint32_t node, uint32_t packet)
{
    if (packet == CM_PKT_NODE_STATUS_1 || packet == CM_PKT_NODE_STATUS_2)
        return 8;
    if (packet == CM_PKT_NODE_STATUS_3)
        return 5;
    if (node == CM_NODE_BMS) {
        switch (packet) {
        case CM_PKT_BMS_STATUS: return 6;
        case CM_PKT_BMS_CURRENT: return 8;
        case CM_PKT_BMS_SUMMARY: return 6;
        case CM_PKT_BMS_CHARGING: return 1;
        case CM_PKT_SEG_SUMMARY: return 8;
        case CM_PKT_SEG_VOLTAGE: return 8;
        case CM_PKT_SEG_TEMPERATURE: return 8;
        default: return 0;
        }
    }
    if (node == CM_NODE_PRECHARGE && packet == CM_PKT_PRE_STATUS)
        return 8;
    if (node == CM_NODE_ELCON && packet == CM_PKT_ELCON_STATUS)
        return 5;
    return 0;
}

static bool apply_bms(cm_model_t *m, uint32_t packet, uint32_t sub, const cm_frame_t *f)
{
    const uint8_t *d = f->data;
    const unsigned seg_id = (sub >> 2) & 0x3Fu;
    const unsigned group = sub & 0x3u;

    switch (packet) {
    case CM_PKT_BMS_STATUS:
        m->bms_flags = be16(&d[0]);
        m->bms_i2c_errors = be32(&d[2]);
        touch(&m->bms_status_rx, f->t_ms);
        return true;
    case CM_PKT_BMS_CURRENT:
        m->current_pos_ma = (int32_t)be32(&d[0]);
        m->current_neg_ma = (int32_t)be32(&d[4]);
        touch(&m->bms_current_rx, f->t_ms);
        return true;
    case CM_PKT_BMS_SUMMARY:
        m->min_cell_mv = be16(&d[0]);
        m->max_cell_mv = be16(&d[2]);
        m->min_temp_c = (int8_t)d[4];
        m->max_temp_c = (int8_t)d[5];
        touch(&m->bms_summary_rx, f->t_ms);
        return true;
    case CM_PKT_BMS_CHARGING:
        m->charge_state = d[0];
        touch(&m->bms_charge_rx, f->t_ms);
        if (d[0] == CM_CHARGE_CC || d[0] == CM_CHARGE_CV)
            touch(&m->bms_charging_rx, f->t_ms);
        return true;
    default:
        break;
    }

    if (seg_id >= CM_SEG_SLOTS)
        return false;
    cm_segment_t *s = &m->seg[seg_id];

    switch (packet) {
    case CM_PKT_SEG_SUMMARY:
        s->flags = be16(&d[0]);
        s->degraded = be16(&d[2]);
        s->balance = be16(&d[4]);
        s->max_correction = be16(&d[6]);
        touch(&s->summary_rx, f->t_ms);
        return true;
    case CM_PKT_SEG_VOLTAGE:
        for (int i = 0; i < 4; i++)
            s->cell_mv[group * 4 + i] = be16(&d[i * 2]);
        touch(&s->volt_rx[group], f->t_ms);
        return true;
    case CM_PKT_SEG_TEMPERATURE:
        if (group >= CM_SEG_TEMP_GROUPS)
            return false;
        for (int i = 0; i < 8; i++)
            s->therm_c[group * 8 + i] = (int8_t)d[i];
        touch(&s->temp_rx[group], f->t_ms);
        return true;
    default:
        return false;
    }
}

bool cm_model_apply(cm_model_t *m, const cm_frame_t *f)
{
    m->frames_total++;
    if (!f->ext) {
        m->frames_std_id++;
        return false;
    }

    const uint32_t node = CM_ID_NODE(f->id);
    const uint32_t packet = CM_ID_PACKET(f->id);
    const uint32_t sub = CM_ID_SUB(f->id);

    const uint8_t need = needed_len(node, packet);
    if (need == 0) {
        m->frames_other++;
        return false;
    }
    if (f->dlc < need) {
        m->frames_bad_len++;
        return false;
    }

    bool ok = false;
    if (packet >= CM_PKT_NODE_STATUS_1 && packet <= CM_PKT_NODE_STATUS_3) {
        if (node == CM_NODE_BMS)
            ok = apply_node_status(&m->bms_node, packet, f);
        else if (node == CM_NODE_PRECHARGE)
            ok = apply_node_status(&m->pre_node, packet, f);
    } else if (node == CM_NODE_BMS) {
        ok = apply_bms(m, packet, sub, f);
    } else if (node == CM_NODE_PRECHARGE) {
        m->pre_precharge_v = be16(&f->data[0]);
        m->pre_tractive_v = be16(&f->data[2]);
        m->pre_flags = be16(&f->data[4]);
        m->pre_relays = f->data[6];
        m->pre_state = f->data[7];
        touch(&m->pre_rx, f->t_ms);
        ok = true;
    } else if (node == CM_NODE_ELCON) {
        /* Same decode as monorepo elcon::StatusMessage: V, A, status bits 0-4. */
        m->elcon_out_dv = be16(&f->data[0]);
        m->elcon_out_da = be16(&f->data[2]);
        m->elcon_flags = f->data[4] & 0x1Fu;
        touch(&m->elcon_rx, f->t_ms);
        ok = true;
    }

    if (ok)
        m->frames_decoded++;
    else
        m->frames_other++;
    return ok;
}

/* ---- Names (match dashboard/frontend labels in the monorepo) ------------- */
static const char *const k_master_flags[CM_MF_COUNT] = {
    "CAN offline", "No config", "Deadline overrun", "Bad reference", "Overtemperature",
    "Bad current sensor", "Overcurrent (threshold)", "Overcurrent (measured)", "Segment error",
    "Bad segment count", "Bad EEPROM",
};
static const char *const k_segment_flags[CM_SF_COUNT] = {
    "Disconnected", "Bad cell count", "Bad thermistor count", "Bad rail voltage",
    "Unreliable communication", "Unreliable measurement", "Undervoltage", "Overvoltage",
    "Undertemperature", "Overtemperature", "Balancer overtemperature",
};
static const char *const k_pre_flags[CM_PF_COUNT] = {
    "Reserved", "Precharge closed", "AIR+ closed", "AIR- closed", "Precharge sample voltage",
    "Waiting for TS voltage to fall", "Waiting activation", "Shutdown open", "Precharge open", "AIR+ open",
    "AIR- open", "Deactivation", "Slow deviation", "Fast deviation", "Rate limit",
};
static const char *const k_pre_states[CM_PRE_STATE_COUNT] = {
    "LED check", "Precheck", "Standby", "Precharge", "Precharge hold", "Active",
};
const uint8_t cm_cart_relays[CM_CART_RELAY_COUNT] = { CM_RELAY_AIR_POS, CM_RELAY_AIR_NEG, CM_RELAY_PRECHARGE };
static const char *const k_charge[3] = { "CC", "CV", "Complete" };
static const char *const k_elcon_flags[CM_EF_COUNT] = {
    "Hardware failure", "Overtemperature", "Input voltage fault", "Battery not detected", "Communication timeout",
};

const char *cm_bms_master_flag_name(unsigned b) { return b < CM_MF_COUNT ? k_master_flags[b] : "Unknown"; }
const char *cm_bms_segment_flag_name(unsigned b) { return b < CM_SF_COUNT ? k_segment_flags[b] : "Unknown"; }
const char *cm_pre_flag_name(unsigned b) { return b < CM_PF_COUNT ? k_pre_flags[b] : "Unknown"; }
const char *cm_pre_state_name(unsigned s) { return s < CM_PRE_STATE_COUNT ? k_pre_states[s] : "Unknown"; }
const char *cm_pre_relay_name(unsigned r) {
    switch (r) {
    case CM_RELAY_AIR_POS: return "AIR+";
    case CM_RELAY_AIR_NEG: return "AIR-";
    case CM_RELAY_PRECHARGE: return "Precharge";
    default: return "Unknown";
    }
}
const char *cm_charge_state_name(unsigned s) { return s < 3 ? k_charge[s] : "Unknown"; }
const char *cm_elcon_flag_name(unsigned b) { return b < CM_EF_COUNT ? k_elcon_flags[b] : "Unknown"; }
