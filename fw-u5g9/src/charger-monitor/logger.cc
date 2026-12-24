#include "logger.hh"

#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "ff.h"

#include "cm_pack.h"
#include "file_server.hh"
#include "rtc_clock.hh"
#include "sd_card.hh"
#include "settings.hh"
#include "version.hh"

namespace {
constexpr char k_log_dir[] = "CMLOG";
constexpr uint32_t k_close_after_ms = 5u * 60u * 1000u; /* no fresh BMS status for 5 min */
constexpr uint32_t k_sample_ms = 1000u;
constexpr uint32_t k_sync_ms = 5000u;
constexpr uint32_t k_write_chunk = 16384u; /* max bytes per file per poll */
constexpr uint32_t k_csv_buf = 64u * 1024u;
constexpr uint32_t k_can_buf = 128u * 1024u;
constexpr uint64_t k_free_reserve = 4u * 1024u * 1024u; /* delete old sessions below this much free space */
constexpr unsigned k_prune_max = 4u;                    /* sessions deleted per attempt */
constexpr uint32_t k_prune_retry_ms = 5000u;            /* between attempts while short of space */

/* ---- bounded byte rings; a record is queued whole or dropped ------------- */
struct Ring {
    uint8_t *buf;
    uint32_t size, head, tail; /* head = write, tail = read */
};

uint8_t s_csv_mem[k_csv_buf];
uint8_t s_can_mem[k_can_buf];
Ring s_csv_ring{s_csv_mem, k_csv_buf, 0, 0};
Ring s_can_ring{s_can_mem, k_can_buf, 0, 0};

uint32_t ring_used(const Ring *r) {
    return (r->head + r->size - r->tail) % r->size;
}

bool ring_put(Ring *r, const char *data, uint32_t len) {
    if (len >= r->size - ring_used(r))
        return false;
    for (uint32_t i = 0; i < len; i++) {
        r->buf[r->head] = static_cast<uint8_t>(data[i]);
        r->head = (r->head + 1u) % r->size;
    }
    return true;
}

/* ---- state --------------------------------------------------------------- */
log_status_t s_st{};
FIL s_csv, s_can;
bool s_csv_open = false, s_can_open = false;
uint32_t s_t0 = 0; /* HAL tick at session start */
uint32_t s_last_sample = 0, s_last_sync = 0, s_last_bms_fresh = 0;
uint32_t s_marks = 0;
uint32_t s_reported_dropped = 0;
bool s_formatting = false;
bool s_card_full = false; /* latched: no room even after pruning */
uint32_t s_last_prune_try = 0;
uint32_t s_pruned[k_prune_max * 2]{}; /* deleted sessions not yet logged as events */
unsigned s_pruned_n = 0;

/* Last logged values, for event rows. -1 = not logged yet in this session. */
struct {
    int32_t bms_flags, charge_state, pre_state, pre_relays, pre_flags, replay, elcon_flags;
    int32_t seg_flags[CM_PACK_FITTED_SEGMENTS], seg_balance[CM_PACK_FITTED_SEGMENTS];
    int8_t q_status, q_current, q_summary, q_charge, q_pre, q_elcon, q_seg[CM_PACK_FITTED_SEGMENTS];
} s_last{};

uint32_t rel(uint32_t now) {
    return now - s_t0;
}

/* Formats one record into the CSV ring (whole or dropped). */
#if defined(__GNUC__)
__attribute__((format(printf, 1, 2)))
#endif
void csv(const char *fmt, ...) {
    static char line[4096];
    std::va_list ap;
    va_start(ap, fmt);
    const int n = std::vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    if (n <= 0 || static_cast<size_t>(n) >= sizeof line || !ring_put(&s_csv_ring, line, static_cast<uint32_t>(n)))
        s_st.dropped++;
    else
        s_st.records++;
}

/* ---- row builder for the wide snapshot row -------------------------------- */
struct Sb {
    char *p;
    size_t size, len;
};

#if defined(__GNUC__)
__attribute__((format(printf, 2, 3)))
#endif
void sb(Sb *b, const char *fmt, ...) {
    if (b->len + 1 >= b->size)
        return;
    std::va_list ap;
    va_start(ap, fmt);
    const int n = std::vsnprintf(b->p + b->len, b->size - b->len, fmt, ap);
    va_end(ap);
    if (n > 0)
        b->len = b->len + static_cast<size_t>(n) < b->size ? b->len + static_cast<size_t>(n) : b->size - 1;
}

int q_code(const cm_rx_t *rx, uint32_t now, uint32_t timeout) {
    const cm_quality_t q = cm_quality(rx, now, timeout);
    return q == CM_Q_FRESH ? 2 : q == CM_Q_STALE ? 1 : 0;
}

const char *q_name(int q) {
    return q == 2 ? "fresh" : q == 1 ? "stale" : "missing";
}

/* ---- header --------------------------------------------------------------- */
void write_header(uint32_t now, bool replay) {
    char iso[24];
    rtc_clock_iso(iso, sizeof iso);
    csv("H,schema,cm-log,1\n");
    csv("H,firmware,%s\n", CM_FW_VERSION);
    csv("H,session,%lu\n", static_cast<unsigned long>(s_st.session));
    csv("H,pack_map,%s\n", CM_PACK_MAP_ID);
    csv("H,fitted_segments,%u\n", CM_PACK_FITTED_SEGMENTS);
    csv("H,rtc_valid,%d\n", rtc_clock_valid() ? 1 : 0);
    csv("H,start_utc,%s\n", iso);
    csv("H,start_uptime_ms,%lu\n", static_cast<unsigned long>(now));
    csv("H,source,%s\n", replay ? "replay" : "can");
    csv("H,raw_can_file,%d\n", s_st.raw_can ? 1 : 0);
    csv("H,quality_codes,0=missing,1=stale,2=fresh\n");
    csv("H,cell_busbar,C0=A1,C1=B4,C2=A2,C3=B5,C4=A3,C5=B6,C6=A4,C7=B7,C8=A8,C9=B3,C10=A7,C11=B2,C12=A6,C13=B1\n");
    csv("H,thermistors,ch0-3=balancer,ch4-10=A-T1..A-T7 (provisional),ch11-17=B-T1..B-T7 (provisional)\n");
    csv("H,current_sign,unconfirmed\n");

    static char cols[2048];
    Sb b{cols, sizeof cols, 0};
    sb(&b, "H,columns,S,t_ms,bms_q,bms_flags,i2c_errors,cur_q,hv_pos_ma,hv_neg_ma,sum_q,min_cell_mv,max_cell_mv,"
           "min_temp_c,max_temp_c,chg_q,chg_state,pre_q,pre_state,pre_relays,pre_flags,ts_v,pc_v,"
           "elc_q,elc_flags,elc_out_mv,elc_out_ma");
    for (unsigned s = 0; s < CM_PACK_FITTED_SEGMENTS; s++) {
        const auto L = static_cast<char>('A' + s);
        sb(&b, ",%c_q,%c_flags,%c_balance,%c_degraded,%c_vq", L, L, L, L, L);
        for (unsigned c = 0; c < CM_PACK_CELLS; c++)
            sb(&b, ",%c_c%u_mv", L, c);
        sb(&b, ",%c_tq", L);
        for (unsigned t = 0; t < CM_SEG_BAL_THERMS + CM_PACK_CELL_THERMS; t++)
            sb(&b, ",%c_ch%u_c", L, t);
    }
    sb(&b, "\n");
    if (b.len + 1 < b.size && ring_put(&s_csv_ring, cols, static_cast<uint32_t>(b.len)))
        s_st.records++;
    else
        s_st.dropped++;
}

/* ---- snapshot row --------------------------------------------------------- */
void write_sample(const cm_model_t *m, uint32_t now) {
    static char row[4096];
    Sb b{row, sizeof row, 0};
    sb(&b, "S,%lu", static_cast<unsigned long>(rel(now)));

    sb(&b, ",%d,%u,%lu", q_code(&m->bms_status_rx, now, CM_TIMEOUT_FAST_MS), m->bms_flags,
       static_cast<unsigned long>(m->bms_i2c_errors));
    if (m->bms_current_rx.count)
        sb(&b, ",%d,%ld,%ld", q_code(&m->bms_current_rx, now, CM_TIMEOUT_FAST_MS), static_cast<long>(m->current_pos_ma),
           static_cast<long>(m->current_neg_ma));
    else
        sb(&b, ",0,,");
    sb(&b, ",%d", q_code(&m->bms_summary_rx, now, CM_TIMEOUT_FAST_MS));
    if (m->bms_summary_rx.count && m->min_cell_mv <= m->max_cell_mv)
        sb(&b, ",%u,%u", m->min_cell_mv, m->max_cell_mv);
    else
        sb(&b, ",,");
    if (m->bms_summary_rx.count && m->min_temp_c <= m->max_temp_c)
        sb(&b, ",%d,%d", m->min_temp_c, m->max_temp_c);
    else
        sb(&b, ",,");
    sb(&b, ",%d,", q_code(&m->bms_charge_rx, now, CM_TIMEOUT_CHARGE_MS));
    if (m->bms_charge_rx.count)
        sb(&b, "%u", m->charge_state);
    sb(&b, ",%d", q_code(&m->pre_rx, now, CM_TIMEOUT_FAST_MS));
    if (m->pre_rx.count)
        sb(&b, ",%u,%u,%u,%u,%u", m->pre_state, m->pre_relays, m->pre_flags, m->pre_tractive_v, m->pre_precharge_v);
    else
        sb(&b, ",,,,,");
    sb(&b, ",%d", q_code(&m->elcon_rx, now, CM_TIMEOUT_ELCON_MS));
    if (m->elcon_rx.count) /* Elcon resolution is 0.1 V / 0.1 A */
        sb(&b, ",%u,%lu,%lu", m->elcon_flags, static_cast<unsigned long>(m->elcon_out_dv) * 100u,
           static_cast<unsigned long>(m->elcon_out_da) * 100u);
    else
        sb(&b, ",,,");

    for (unsigned s = 0; s < CM_PACK_FITTED_SEGMENTS; s++) {
        const cm_segment_t *g = &m->seg[s];
        sb(&b, ",%d,%u,%u,%u,", q_code(&g->summary_rx, now, CM_TIMEOUT_SEGMENT_MS), g->flags, g->balance, g->degraded);
        for (unsigned i = 0; i < CM_SEG_VOLT_GROUPS; i++)
            sb(&b, "%d", q_code(&g->volt_rx[i], now, CM_TIMEOUT_SEGMENT_MS));
        for (unsigned c = 0; c < CM_PACK_CELLS; c++) {
            if (g->volt_rx[c / 4].count && g->cell_mv[c] != CM_MV_NONE)
                sb(&b, ",%u", g->cell_mv[c]);
            else
                sb(&b, ",");
        }
        sb(&b, ",");
        for (unsigned i = 0; i < CM_SEG_TEMP_GROUPS; i++)
            sb(&b, "%d", q_code(&g->temp_rx[i], now, CM_TIMEOUT_SEGMENT_MS));
        for (unsigned t = 0; t < CM_SEG_BAL_THERMS + CM_PACK_CELL_THERMS; t++) {
            if (g->temp_rx[t / 8].count && g->therm_c[t] != CM_TEMP_NONE)
                sb(&b, ",%d", g->therm_c[t]);
            else
                sb(&b, ",");
        }
    }
    sb(&b, "\n");
    if (b.len + 1 < b.size && ring_put(&s_csv_ring, row, static_cast<uint32_t>(b.len)))
        s_st.records++;
    else
        s_st.dropped++;
}

/* ---- event rows ----------------------------------------------------------- */
void flag_names(char *out, size_t size, uint16_t flags, const char *(*name)(unsigned)) {
    Sb b{out, size, 0};
    out[0] = '\0';
    for (unsigned i = 0; i < 16; i++)
        if (flags & (1u << i))
            sb(&b, "%s%s", b.len ? ";" : "", name(i));
}

void quality_event(int8_t *last, int q, const char *group, uint32_t now) {
    if (*last == q)
        return;
    *last = static_cast<int8_t>(q);
    csv("E,%lu,QUALITY,%s,%s\n", static_cast<unsigned long>(rel(now)), group, q_name(q));
}

void write_events(const cm_model_t *m, uint32_t now, bool replay) {
    char names[256];
    const unsigned long t = rel(now);

    if (s_last.replay != static_cast<int32_t>(replay)) {
        s_last.replay = replay ? 1 : 0;
        csv("E,%lu,SOURCE,%s\n", t, replay ? "replay" : "can");
    }

    quality_event(&s_last.q_status, q_code(&m->bms_status_rx, now, CM_TIMEOUT_FAST_MS), "bms_status", now);
    quality_event(&s_last.q_current, q_code(&m->bms_current_rx, now, CM_TIMEOUT_FAST_MS), "bms_current", now);
    quality_event(&s_last.q_summary, q_code(&m->bms_summary_rx, now, CM_TIMEOUT_FAST_MS), "bms_summary", now);
    quality_event(&s_last.q_charge, q_code(&m->bms_charge_rx, now, CM_TIMEOUT_CHARGE_MS), "charge_state", now);
    quality_event(&s_last.q_pre, q_code(&m->pre_rx, now, CM_TIMEOUT_FAST_MS), "precharge", now);
    quality_event(&s_last.q_elcon, q_code(&m->elcon_rx, now, CM_TIMEOUT_ELCON_MS), "charger", now);
    if (m->elcon_rx.count && s_last.elcon_flags != m->elcon_flags) {
        s_last.elcon_flags = m->elcon_flags;
        flag_names(names, sizeof names, m->elcon_flags, cm_elcon_flag_name);
        csv("E,%lu,CHARGER,flags=0x%02X,%s\n", t, m->elcon_flags, names);
    }

    if (m->bms_status_rx.count && s_last.bms_flags != m->bms_flags) {
        s_last.bms_flags = m->bms_flags;
        flag_names(names, sizeof names, m->bms_flags, cm_bms_master_flag_name);
        csv("E,%lu,BMS_FLAGS,0x%04X,%s\n", t, m->bms_flags, names);
    }
    if (m->bms_charge_rx.count && s_last.charge_state != m->charge_state) {
        s_last.charge_state = m->charge_state;
        csv("E,%lu,CHARGE_STATE,%s\n", t, cm_charge_state_name(m->charge_state));
    }
    if (m->pre_rx.count &&
        (s_last.pre_state != m->pre_state || s_last.pre_relays != m->pre_relays || s_last.pre_flags != m->pre_flags)) {
        s_last.pre_state = m->pre_state;
        s_last.pre_relays = m->pre_relays;
        s_last.pre_flags = m->pre_flags;
        flag_names(names, sizeof names, m->pre_flags & CM_CART_PRE_FLAGS, cm_pre_flag_name);
        csv("E,%lu,PRECHARGE,%s,relays=0x%X,flags=0x%04X,%s\n", t, cm_pre_state_name(m->pre_state), m->pre_relays,
            m->pre_flags, names);
    }
    for (unsigned s = 0; s < CM_PACK_FITTED_SEGMENTS; s++) {
        const cm_segment_t *g = &m->seg[s];
        char group[16];
        std::snprintf(group, sizeof group, "seg_%c", static_cast<char>('A' + s));
        quality_event(&s_last.q_seg[s], q_code(&g->summary_rx, now, CM_TIMEOUT_SEGMENT_MS), group, now);
        if (!g->summary_rx.count)
            continue;
        if (s_last.seg_flags[s] != g->flags) {
            s_last.seg_flags[s] = g->flags;
            flag_names(names, sizeof names, g->flags, cm_bms_segment_flag_name);
            csv("E,%lu,SEG_FLAGS,%c,0x%04X,%s\n", t, static_cast<char>('A' + s), g->flags, names);
        }
        if (s_last.seg_balance[s] != g->balance) {
            s_last.seg_balance[s] = g->balance;
            csv("E,%lu,BALANCE,%c,0x%04X\n", t, static_cast<char>('A' + s), g->balance);
        }
    }
    for (unsigned i = 0; i < s_pruned_n; i++)
        csv("E,%lu,PRUNED,S%04lu\n", t, static_cast<unsigned long>(s_pruned[i]));
    s_pruned_n = 0;
    if (s_st.dropped != s_reported_dropped) {
        s_reported_dropped = s_st.dropped;
        csv("E,%lu,DROPPED,%lu\n", t, static_cast<unsigned long>(s_st.dropped));
    }
}

/* ---- file output ---------------------------------------------------------- */
void close_files(void) {
    /* f_close writes the directory entry, so the data written so far keeps its
     * size instead of reading as a 0-byte file. */
    if (s_csv_open)
        f_close(&s_csv);
    if (s_can_open)
        f_close(&s_can);
    s_csv_open = s_can_open = false;
    s_csv_ring.head = s_csv_ring.tail = 0;
    s_can_ring.head = s_can_ring.tail = 0;
}

void fail(FRESULT r) {
    /* A write error ends the session (the file stays as written, without a
     * close record) and hands the card back to detection. Live data goes on. */
    close_files();
    sd_card_fault(r);
    s_st.state = LOG_CARD_ERROR;
}

void card_full(void) {
    /* Nothing left to delete: end the session (it reads as incomplete) and
     * don't open another until there is room, so a full card can't fill up
     * with empty session files. The card itself is fine, so it stays mounted. */
    const bool empty = s_csv_open && f_size(&s_csv) == 0;
    close_files();
    if (empty) { /* nothing fitted at all: don't leave an empty session file */
        char path[32];
        std::snprintf(path, sizeof path, "%s/S%04lu.CSV", k_log_dir, static_cast<unsigned long>(s_st.session));
        f_unlink(path);
        std::snprintf(path, sizeof path, "%s/S%04lu.CAN", k_log_dir, static_cast<unsigned long>(s_st.session));
        f_unlink(path);
    }
    sd_card_refresh_free(); /* the latch is cleared only once this shows room */
    s_card_full = true;
    s_st.state = LOG_CARD_FULL;
}

/* Session number of a session file name ("S0012.CSV" / "S0012.CAN"), or 0. */
uint32_t session_of(const char *name) {
    if (std::strlen(name) != 9 || name[0] != 'S' || name[5] != '.' ||
        (std::strcmp(name + 6, "CSV") != 0 && std::strcmp(name + 6, "CAN") != 0))
        return 0;
    uint32_t n = 0;
    for (int i = 1; i < 5; i++) {
        if (name[i] < '0' || name[i] > '9')
            return 0;
        n = n * 10u + static_cast<uint32_t>(name[i] - '0');
    }
    return n;
}

/* Delete the oldest completed session (.CSV and .CAN): never the one being
 * recorded or the one the ESP32 is downloading. Returns false if there was
 * nothing to delete or the delete failed. */
bool prune_oldest_session(void) {
    const uint32_t busy = session_of(file_server_open_name());
    uint32_t oldest = 0;
    DIR dir;
    FILINFO fi;
    if (f_opendir(&dir, k_log_dir) != FR_OK)
        return false;
    while (f_readdir(&dir, &fi) == FR_OK && fi.fname[0]) {
        const uint32_t n = session_of(fi.fname);
        if (!n || n == busy || ((s_csv_open || s_card_full) && n == s_st.session))
            continue;
        if (!oldest || n < oldest)
            oldest = n;
    }
    f_closedir(&dir);
    if (!oldest)
        return false;

    char path[32];
    bool deleted = false;
    static constexpr const char *ext[] = {"CSV", "CAN"};
    for (unsigned i = 0; i < 2; i++) {
        std::snprintf(path, sizeof path, "%s/S%04lu.%s", k_log_dir, static_cast<unsigned long>(oldest), ext[i]);
        const FRESULT r = f_unlink(path);
        if (r == FR_OK)
            deleted = true;
        else if (r != FR_NO_FILE)
            return false;
    }
    if (!deleted)
        return false;
    sd_card_refresh_free();
    if (s_pruned_n < sizeof s_pruned / sizeof s_pruned[0])
        s_pruned[s_pruned_n++] = oldest;
    return true;
}

bool short_of_space(void) {
    const sd_info_t *sd = sd_card_info();
    return sd->state == SD_READY && sd->free_known && sd->free_bytes < k_free_reserve;
}

/* Delete old sessions until k_free_reserve is free (at most k_prune_max per call,
 * and only every k_prune_retry_ms while there is nothing left to delete).
 * Returns true if there is room. */
bool make_room(uint32_t now) {
    if (!short_of_space())
        return true;
    if (now - s_last_prune_try < k_prune_retry_ms)
        return false;
    s_last_prune_try = now;
    for (unsigned i = 0; i < k_prune_max && short_of_space(); i++)
        if (!prune_oldest_session())
            break;
    return !short_of_space();
}

bool drain(Ring *r, FIL *f, uint32_t limit) {
    unsigned pruned = 0;
    while (ring_used(r) && limit) {
        uint32_t n = r->head >= r->tail ? r->head - r->tail : r->size - r->tail;
        if (n > limit)
            n = limit;
        UINT written = 0;
        const FRESULT res = f_write(f, &r->buf[r->tail], n, &written);
        r->tail = (r->tail + written) % r->size;
        limit -= written;
        if (res != FR_OK) {
            fail(res);
            return false;
        }
        if (written < n) {
            /* Card full: make room and write the rest of this chunk. */
            if (pruned < k_prune_max && prune_oldest_session()) {
                pruned++;
                continue;
            }
            card_full();
            return false;
        }
    }
    return true;
}

void close_session(uint32_t now, const char *reason) {
    if (!s_csv_open)
        return;
    /* Empty the ring first, so the clean-close record always has room. */
    if (!drain(&s_csv_ring, &s_csv, UINT32_MAX))
        return;
    csv("C,%lu,clean,%s,records=%lu,dropped=%lu,can_frames=%lu,can_dropped=%lu\n", static_cast<unsigned long>(rel(now)),
        reason, static_cast<unsigned long>(s_st.records) + 1u, static_cast<unsigned long>(s_st.dropped),
        static_cast<unsigned long>(s_st.can_frames), static_cast<unsigned long>(s_st.can_dropped));
    if (!drain(&s_csv_ring, &s_csv, UINT32_MAX))
        return;
    FRESULT r = f_close(&s_csv);
    s_csv_open = false;
    if (s_can_open) {
        if (!drain(&s_can_ring, &s_can, UINT32_MAX))
            return;
        const FRESULT rc = f_close(&s_can);
        s_can_open = false;
        if (r == FR_OK)
            r = rc;
    }
    if (r != FR_OK)
        fail(r);
    else
        sd_card_refresh_free();
}

uint32_t next_session_number(void) {
    DIR dir;
    FILINFO fi;
    uint32_t max = 0;
    if (f_opendir(&dir, k_log_dir) != FR_OK)
        return 1;
    while (f_readdir(&dir, &fi) == FR_OK && fi.fname[0]) {
        const uint32_t n = session_of(fi.fname);
        if (n > max)
            max = n;
    }
    f_closedir(&dir);
    return max + 1;
}

void open_session(const cm_model_t *m, uint32_t now, bool replay) {
    FRESULT r = f_mkdir(k_log_dir);
    if (r == FR_DENIED && prune_oldest_session()) /* FR_DENIED: no free cluster */
        r = f_mkdir(k_log_dir);
    if (r == FR_DENIED) {
        card_full();
        return;
    }
    if (r != FR_OK && r != FR_EXIST) {
        fail(r);
        return;
    }
    const uint32_t n = next_session_number();
    char path[32];
    std::snprintf(path, sizeof path, "%s/S%04lu.CSV", k_log_dir, static_cast<unsigned long>(n));
    r = f_open(&s_csv, path, FA_CREATE_NEW | FA_WRITE);
    if (r == FR_DENIED && prune_oldest_session())
        r = f_open(&s_csv, path, FA_CREATE_NEW | FA_WRITE);
    if (r == FR_DENIED) {
        card_full();
        return;
    }
    if (r != FR_OK) {
        fail(r);
        return;
    }
    s_csv_open = true;
    s_st.raw_can = settings_get()->raw_can_capture;
    if (s_st.raw_can) {
        std::snprintf(path, sizeof path, "%s/S%04lu.CAN", k_log_dir, static_cast<unsigned long>(n));
        s_can_open = f_open(&s_can, path, FA_CREATE_NEW | FA_WRITE) == FR_OK;
        s_st.raw_can = s_can_open;
    }

    s_st.session = n;
    s_st.records = s_st.dropped = s_st.can_frames = s_st.can_dropped = 0;
    s_reported_dropped = 0;
    s_marks = 0;
    s_t0 = now;
    s_last_sample = now - k_sample_ms; /* first sample now */
    s_last_sync = now;
    std::memset(&s_last, 0xFF, sizeof s_last); /* everything "not logged yet" */
    s_csv_ring.head = s_csv_ring.tail = 0;
    s_can_ring.head = s_can_ring.tail = 0;
    write_header(now, replay);
    if (s_can_open) {
        char hdr[96];
        const int k =
            std::snprintf(hdr, sizeof hdr, "H,schema,cm-can,1\nH,session,%lu\nH,columns,F,t_ms,id,ide,dlc,data\n",
                          static_cast<unsigned long>(n));
        ring_put(&s_can_ring, hdr, static_cast<uint32_t>(k));
    }
    (void)m;
    s_st.state = LOG_RECORDING;
}
} // namespace

/* ---- public --------------------------------------------------------------- */
const log_status_t *logger_status(void) {
    return &s_st;
}

void logger_poll(const cm_model_t *m, uint32_t now, bool replay) {
    if (s_formatting)
        return;
    sd_card_poll(now);
    const sd_info_t *sd = sd_card_info();

    if (sd->state != SD_READY)
        s_card_full = false; /* card removed or failed: a new card starts afresh */

    if (!s_csv_open) {
        /* make_room() deletes old sessions ahead of the next one. A latched
         * full card is released once the known free space is back above the
         * reserve (e.g. a download finished and its session could be deleted). */
        if (sd->state == SD_READY && make_room(now) && sd->free_known)
            s_card_full = false;
        s_st.state = sd->state != SD_READY ? (sd->state == SD_ERROR ? LOG_CARD_ERROR : LOG_NO_CARD)
                     : s_card_full         ? LOG_CARD_FULL
                                           : LOG_WAITING;
        if (s_st.state == LOG_WAITING && cm_quality(&m->bms_status_rx, now, CM_TIMEOUT_FAST_MS) == CM_Q_FRESH) {
            s_last_bms_fresh = now;
            open_session(m, now, replay);
        }
        if (!s_csv_open)
            return;
    }

    if (cm_quality(&m->bms_status_rx, now, CM_TIMEOUT_FAST_MS) == CM_Q_FRESH)
        s_last_bms_fresh = now;
    else if (now - s_last_bms_fresh >= k_close_after_ms) {
        close_session(now, "bms_silent_5min");
        return;
    }

    write_events(m, now, replay);
    if (now - s_last_sample >= k_sample_ms) {
        s_last_sample += k_sample_ms;
        if (now - s_last_sample >= k_sample_ms)
            s_last_sample = now; /* don't try to catch up after a stall */
        write_sample(m, now);
    }

    if (!drain(&s_csv_ring, &s_csv, k_write_chunk))
        return;
    if (s_can_open && !drain(&s_can_ring, &s_can, k_write_chunk))
        return;
    if (now - s_last_sync >= k_sync_ms) {
        s_last_sync = now;
        FRESULT r = f_sync(&s_csv);
        if (r == FR_OK && s_can_open)
            r = f_sync(&s_can);
        if (r != FR_OK) {
            fail(r);
            return;
        }
        sd_card_refresh_free(); /* cheap: FatFs keeps the free cluster count */
        make_room(now);         /* keep the reserve ahead of the writes */
    }
}

void logger_can_frame(const cm_frame_t *f) {
    if (!s_can_open || static_cast<int32_t>(f->t_ms - s_t0) < 0) /* queued before the session opened */
        return;
    char line[64];
    int n = std::snprintf(line, sizeof line, "F,%lu,%08lX,%c,%u,", static_cast<unsigned long>(f->t_ms - s_t0),
                          static_cast<unsigned long>(f->id), f->ext ? 'E' : 'S', f->dlc);
    for (unsigned i = 0; i < f->dlc && n + 3 < static_cast<int>(sizeof line); i++)
        n += std::snprintf(line + n, sizeof line - static_cast<size_t>(n), "%02X", f->data[i]);
    line[n++] = '\n';
    if (ring_put(&s_can_ring, line, static_cast<uint32_t>(n)))
        s_st.can_frames++;
    else
        s_st.can_dropped++;
}

uint32_t logger_mark(uint32_t now) {
    if (!s_csv_open)
        return 0;
    csv("E,%lu,MARK,%lu\n", static_cast<unsigned long>(rel(now)), static_cast<unsigned long>(++s_marks));
    return s_marks;
}

void logger_rtc_set(uint32_t now) {
    if (!s_csv_open)
        return;
    char iso[24];
    rtc_clock_iso(iso, sizeof iso);
    csv("E,%lu,RTC_SET,%s\n", static_cast<unsigned long>(rel(now)), iso);
}

void logger_settings_changed(void) {
    /* raw CAN applies from the next session: nothing to do now */
}

void logger_prepare_format(uint32_t now) {
    close_session(now, "format");
    s_formatting = true;
    s_st.state = LOG_FORMATTING;
}

bool logger_format(void) {
    const bool ok = sd_card_format();
    s_formatting = false;
    s_card_full = false;
    s_pruned_n = 0;
    s_st.session = 0;
    s_st.state = ok ? LOG_WAITING : LOG_CARD_ERROR;
    return ok;
}
