/*
 * Charger monitor application: passive CAN receive, decode into the live
 * model, LCD Overview, and a text stream on USART1 (forwarded by the ESP32 to
 * its USB serial port).
 *
 * Output lines:
 *   F,<t_ms>,<id hex>,<E|S>,<dlc>,<data hex>   one real CAN frame (capture)
 *   # ...                                        once-a-second diagnostics
 * Input lines (replay from the PC, never sent on CAN):
 *   R,<id hex>,<E|S>,<dlc>,<data hex>
 */
#include "app.hh"

#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iterator>

#include "board.hh"
#include "boot_screen.hh"
#include "can_rx.hh"
#include "cm_model.h"
#include "cm_pack.h"
#include "cm_wire.h"
#include "file_server.hh"
#include "hal/iwdg.hh"
#include "hal/profile.hh"
#include "hal/rtc.hh"
#include "input.hh"
#include "lcd.hh"
#include "link_uart.hh"
#include "logger.hh"
#include "rtc_clock.hh"
#include "settings.hh"
#include "ui.hh"
#include "ui_pages.hh"
#include "version.hh"
#include "watchdog.hh"

extern "C" {
volatile uint32_t g_dump_raw = 1;
cm_model_t g_model;
volatile uint32_t g_replay_frames;
volatile uint32_t g_replay_bad_lines;
}

namespace {
constexpr int k_fitted_segments = CM_PACK_FITTED_SEGMENTS;
// Boot animation after a watchdog or software reset (Finn 06/12/2026: no, go
// straight to the live UI so a reset mid-charge doesn't hide data for 4 s).
// Note: the ST-Link's reset after flashing is a software reset. Set to true to
// play it after every reset.
constexpr bool k_boot_anim_after_fault_reset = false;

uint32_t s_last_report_ms;
uint32_t s_last_ui_ms;
uint32_t s_last_can_ms;    // last real CAN frame
uint32_t s_last_replay_ms; // last injected frame
bool s_seen_can, s_seen_replay;
bool s_ui_dirty;
uint32_t s_marks;
uint32_t s_fault_pc; // the previous boot ended in a hard fault here, or 0
uint32_t s_last_snapshot_ms;
uint32_t s_format_at;
bool s_format_pending;

// What the main loop did while the boot animation played (printed once).
struct BootStats {
    uint32_t start_ms, ui_built_ms;
    uint32_t frames0, can0, snapshots;
    uint32_t max_lcd_ms, max_logger_ms, max_gap_ms, last_pass_ms;
};
BootStats s_boot{};

// Soak measurements for the "# soak:" line, each kept for the last report
// period and since boot. Times are worst single passes in microseconds.
enum WorstIndex { W_LOOP, W_SD, W_FILES, W_LCD, W_COUNT };
struct Soak {
    uint32_t worst[2][W_COUNT]; // [0] this period, [1] since boot
    uint32_t pass_start;        // cycles at the start of the current pass
    uint32_t period_cycles, passes;
    uint32_t min_pass = UINT32_MAX; // cheapest pass since boot, in cycles
    bool started = false;
};
Soak s_soak{};

// Records the time since start (cycles) as a candidate worst case.
void soak_note(WorstIndex what, uint32_t start) {
    const uint32_t us = profile_us(profile_cycles() - start);
    for (unsigned i = 0; i < 2; i++)
        if (us > s_soak.worst[i][what])
            s_soak.worst[i][what] = us;
}

const char *q_name(cm_quality_t q) {
    return q == CM_Q_FRESH ? "fresh" : q == CM_Q_STALE ? "STALE" : "missing";
}

void print_rx(const char *name, const cm_rx_t *rx, uint32_t now, uint32_t timeout) {
    const cm_quality_t q = cm_quality(rx, now, timeout);
    if (q == CM_Q_MISSING)
        std::printf("%s=missing", name);
    else
        std::printf("%s=%s(%" PRIu32 "ms)", name, q_name(q), cm_age_ms(rx, now));
}

void print_flags(uint16_t flags, const char *(*name)(unsigned), unsigned count) {
    if (flags == 0) {
        std::printf("none");
        return;
    }
    for (unsigned b = 0; b < 16; b++)
        if (flags & (1u << b))
            std::printf("[%s]", b < count ? name(b) : "bit?");
}

void report(uint32_t now) {
    const cm_model_t *m = &g_model;
    can_rx_stats_t st;
    uint32_t rec, lec;
    bool passive, off;
    can_rx_stats(&st);
    can_rx_bus_state(&rec, &lec, &passive, &off);

    std::printf("# t=%" PRIu32 " can: %" PRIu32 "bit/s monitor=%s rx=%" PRIu32 " qdrop=%" PRIu32 " fifolost=%" PRIu32
                " rec=%" PRIu32 " lec=%" PRIu32 "%s%s\r\n",
                now, st.bitrate, st.running ? "ON" : "OFF!", st.received, st.queue_drops, st.fifo_lost, rec, lec,
                passive ? " ERROR-PASSIVE" : "", off ? " BUS-OFF" : "");
    std::printf("# decode: total=%" PRIu32 " ok=%" PRIu32 " other=%" PRIu32 " badlen=%" PRIu32 " std=%" PRIu32
                " linkdrop=%" PRIu32 "\r\n",
                m->frames_total, m->frames_decoded, m->frames_other, m->frames_bad_len, m->frames_std_id,
                g_link_tx_dropped_lines);
    // Repeated: the ESP32 is still starting when the boot banner goes out.
    if (s_fault_pc)
        std::printf("# hard fault: previous boot stopped at 0x%08" PRIX32 "\r\n", s_fault_pc);
    std::printf("# replay: frames=%" PRIu32 " badline=%" PRIu32 " droppedline=%" PRIu32 " rxerr=%" PRIu32
                " rxovf=%" PRIu32 "\r\n",
                g_replay_frames, g_replay_bad_lines, g_link_rx_dropped_lines, g_link_rx_errors, g_link_rx_overflows);

    std::printf("# bms: ");
    print_rx("status", &m->bms_status_rx, now, CM_TIMEOUT_FAST_MS);
    std::printf(" flags=");
    print_flags(m->bms_flags, cm_bms_master_flag_name, CM_MF_COUNT);
    std::printf(" i2cerr=%" PRIu32 "\r\n", m->bms_i2c_errors);

    std::printf("# bms: ");
    print_rx("current", &m->bms_current_rx, now, CM_TIMEOUT_FAST_MS);
    if (m->bms_current_rx.count)
        std::printf(" HV+=%" PRId32 "mA HV-=%" PRId32 "mA", m->current_pos_ma, m->current_neg_ma);
    std::printf(" ");
    print_rx("summary", &m->bms_summary_rx, now, CM_TIMEOUT_FAST_MS);
    if (m->bms_summary_rx.count) {
        if (m->min_cell_mv <= m->max_cell_mv)
            std::printf(" cell=%u..%umV", m->min_cell_mv, m->max_cell_mv);
        else
            std::printf(" cell=none-valid");
        if (m->min_temp_c <= m->max_temp_c)
            std::printf(" temp=%d..%dC", m->min_temp_c, m->max_temp_c);
        else
            std::printf(" temp=none-valid");
    }
    std::printf("\r\n");

    std::printf("# bms: charge ");
    const cm_quality_t cq = cm_quality(&m->bms_charge_rx, now, CM_TIMEOUT_CHARGE_MS);
    if (cq == CM_Q_FRESH)
        std::printf("%s\r\n", cm_charge_state_name(m->charge_state));
    else if (cq == CM_Q_STALE)
        std::printf("No charge status, last: %s, %" PRIu32 " s ago\r\n", cm_charge_state_name(m->charge_state),
                    cm_age_ms(&m->bms_charge_rx, now) / 1000u);
    else
        std::printf("No charge status received\r\n");

    for (int s = 0; s < 6; s++) {
        const cm_segment_t *g = &m->seg[s];
        std::printf("# seg %c%s: ", 'A' + s, s < k_fitted_segments ? "" : "(not fitted)");
        print_rx("sum", &g->summary_rx, now, CM_TIMEOUT_SEGMENT_MS);
        std::printf(" V[");
        for (int i = 0; i < CM_SEG_VOLT_GROUPS; i++)
            std::printf("%c", "msF"[cm_quality(&g->volt_rx[i], now, CM_TIMEOUT_SEGMENT_MS)]);
        std::printf("] T[");
        for (int i = 0; i < CM_SEG_TEMP_GROUPS; i++)
            std::printf("%c", "msF"[cm_quality(&g->temp_rx[i], now, CM_TIMEOUT_SEGMENT_MS)]);
        uint16_t lo = 0xFFFF, hi = 0;
        int n = 0;
        for (int c = 0; c < CM_SEG_CELLS; c++)
            if (g->cell_mv[c] != CM_MV_NONE) {
                n++;
                lo = g->cell_mv[c] < lo ? g->cell_mv[c] : lo;
                hi = g->cell_mv[c] > hi ? g->cell_mv[c] : hi;
            }
        std::printf("] cells=%d", n);
        if (n)
            std::printf(" %u..%umV", lo, hi);
        std::printf(" bal=0x%04x deg=0x%04x flags=", g->balance, g->degraded);
        print_flags(g->flags, cm_bms_segment_flag_name, CM_SF_COUNT);
        std::printf("\r\n");
    }

    std::printf("# pre: ");
    print_rx("status", &m->pre_rx, now, CM_TIMEOUT_FAST_MS);
    if (m->pre_rx.count) {
        std::printf(" state=%s ts=%uV pc=%uV relays:", cm_pre_state_name(m->pre_state), m->pre_tractive_v,
                    m->pre_precharge_v);
        for (const auto r : cm_cart_relays)
            std::printf(" %s=%s", cm_pre_relay_name(r), (m->pre_relays >> r) & 1u ? "closed" : "open");
        std::printf(" flags=");
        print_flags(m->pre_flags & CM_CART_PRE_FLAGS, cm_pre_flag_name, CM_PF_COUNT);
    }
    std::printf("\r\n");

    std::printf("# elcon: ");
    print_rx("status", &m->elcon_rx, now, CM_TIMEOUT_ELCON_MS);
    if (m->elcon_rx.count) {
        std::printf(" out=%u.%uV %u.%uA flags=", m->elcon_out_dv / 10u, m->elcon_out_dv % 10u, m->elcon_out_da / 10u,
                    m->elcon_out_da % 10u);
        print_flags(m->elcon_flags, cm_elcon_flag_name, CM_EF_COUNT);
    }
    std::printf("\r\n");
}

void print_worst(const char *name, WorstIndex what) {
    const uint32_t p = s_soak.worst[0][what], b = s_soak.worst[1][what];
    std::printf(" %s=%" PRIu32 ".%" PRIu32 "/%" PRIu32 ".%" PRIu32 "ms", name, p / 1000u, p / 100u % 10u, b / 1000u,
                b / 100u % 10u);
}

// One line a second for long runs: worst passes (last second / since boot),
// main loop passes, load, stack high-water mark and the session counters.
// Load is the share of time spent beyond the cheapest pass seen since boot,
// so an idle loop reads about 0 % and a loop that is always busy 100 %.
void soak_report(uint32_t now) {
    static const char *const state[] = {"nocard", "error", "waiting", "recording", "formatting", "full"};
    const log_status_t *log = logger_status();
    const uint64_t idle = static_cast<uint64_t>(s_soak.passes) * s_soak.min_pass; // every pass at its cheapest
    const uint32_t load = s_soak.period_cycles && idle < s_soak.period_cycles
                              ? static_cast<uint32_t>((s_soak.period_cycles - idle) * 100u / s_soak.period_cycles)
                              : 0u;
    std::printf("# soak: up=%" PRIu32 "s", now / 1000u);
    print_worst("loop", W_LOOP);
    print_worst("sd", W_SD);
    print_worst("files", W_FILES);
    print_worst("lcd", W_LCD);
    std::printf(" passes=%" PRIu32 " load=%" PRIu32 "%% stack=%" PRIu32 "/%" PRIu32 "B log=%s rec=%" PRIu32
                " drop=%" PRIu32 " candrop=%" PRIu32 " lcdstall=%" PRIu32 "\r\n",
                s_soak.passes, load, profile_stack_peak(), profile_stack_size(),
                static_cast<size_t>(log->state) < std::size(state) ? state[log->state] : "?", log->records,
                log->dropped, log->can_dropped, lcd_reload_timeouts());
    std::memset(s_soak.worst[0], 0, sizeof s_soak.worst[0]);
    s_soak.period_cycles = 0;
    s_soak.passes = 0;
}

// A session listing or file chunk for the ESP32: SD reads in the main loop.
bool serve_file_request(const char *line) {
    const uint32_t t0 = profile_cycles();
    const bool handled = file_server_handle(line);
    if (handled)
        soak_note(W_FILES, t0);
    return handled;
}

char *put_hex(char *p, uint32_t v, unsigned digits) {
    static const char hex[] = "0123456789ABCDEF";
    for (unsigned i = digits; i-- > 0;)
        *p++ = hex[(v >> (4u * i)) & 15u];
    return p;
}

// "F,<t_ms>,<id hex8>,<E|S>,<dlc>,<data hex>\r\n" built in one buffer and
// queued as one diagnostic line (dropped before snapshots or file replies).
void dump_frame(const cm_frame_t *f) {
    char line[64]; // longest: 2 + 10 + 1 + 8 + 3 + 2 + 16 + 2 = 44
    char *p = line;
    *p++ = 'F';
    *p++ = ',';
    char dec[11];
    unsigned nd = 0;
    uint32_t t = f->t_ms;
    do {
        dec[nd++] = static_cast<char>('0' + t % 10u);
        t /= 10u;
    } while (t);
    while (nd)
        *p++ = dec[--nd];
    *p++ = ',';
    p = put_hex(p, f->id, 8u);
    *p++ = ',';
    *p++ = f->ext ? 'E' : 'S';
    *p++ = ',';
    *p++ = static_cast<char>('0' + (f->dlc > 8u ? 8u : f->dlc));
    *p++ = ',';
    for (unsigned i = 0; i < f->dlc && i < 8u; i++)
        p = put_hex(p, f->data[i], 2u);
    *p++ = '\r';
    *p++ = '\n';
    link_send_diag(line, static_cast<uint32_t>(p - line));
}

// Parse "R,<id>,<E|S>,<dlc>,<hex>" into a frame.
bool parse_replay(const char *line, cm_frame_t *f) {
    if (line[0] != 'R' || line[1] != ',')
        return false;
    char *p;
    f->id = static_cast<uint32_t>(std::strtoul(line + 2, &p, 16));
    if (*p != ',' || (p[1] != 'E' && p[1] != 'S') || p[2] != ',')
        return false;
    f->ext = p[1] == 'E';
    const unsigned long dlc = std::strtoul(p + 3, &p, 10);
    if (*p != ',' || dlc > 8u)
        return false;
    f->dlc = static_cast<uint8_t>(dlc);
    p++;
    std::memset(f->data, 0, sizeof f->data);
    for (unsigned i = 0; i < f->dlc; i++) {
        char hex[3] = {p[0], p[1], 0};
        char *end;
        f->data[i] = static_cast<uint8_t>(std::strtoul(hex, &end, 16));
        if (end != hex + 2)
            return false;
        p += 2;
    }
    return *p == '\0';
}

// One line on the link once the UI has taken over: proof the firmware ran
// behind the animation, and how smoothly it drew.
void boot_report(uint32_t now) {
    can_rx_stats_t cs;
    can_rx_stats(&cs);
    const uint32_t ms = now - s_boot.start_ms;
    const uint32_t frames = lcd_frame_count() - s_boot.frames0;
    std::printf("# boot: %s after %" PRIu32 " ms, %" PRIu32 " frames (%" PRIu32 " fps), UI built in %" PRIu32
                " ms, worst LCD pass %" PRIu32 " ms, worst SD pass %" PRIu32 " ms, longest loop gap %" PRIu32
                " ms; meanwhile %" PRIu32 " CAN frames, %" PRIu32 " snapshots, %" PRIu32 " CAN queue drops\r\n",
                boot_screen_was_skipped() ? "skipped by button" : "done", ms, frames, ms ? frames * 1000u / ms : 0u,
                s_boot.ui_built_ms, s_boot.max_lcd_ms, s_boot.max_logger_ms, s_boot.max_gap_ms,
                cs.received - s_boot.can0, s_boot.snapshots, cs.queue_drops);
}

void handle_event(ui_event_t ev, uint32_t now) {
    // A button press during the boot animation only skips it (Finn 06/12),
    // except Mark, which is still recorded.
    if (boot_screen_active()) {
        boot_screen_skip();
        if (ev != UI_EV_MARK)
            return;
    }
    if (ev == UI_EV_MARK) {
        s_marks++; // the session log entry is written by ui_event() -> logger_mark()
        std::printf("# MARK %" PRIu32 " at t=%" PRIu32 " ms\r\n", s_marks, now);
    }
    ui_event(ev, now);
    s_ui_dirty = true; // redraw now, not at the next 200 ms tick
}
} // namespace

void app_init(void) {
    profile_start(); // first: paints the unused stack for the high-water mark
    watchdog_capture_reset_cause();
    cm_model_init(&g_model);
    settings_load();
    // Start the UART before the first printf.
    link_rx_start();
    std::printf("\r\n# charger monitor " CM_FW_VERSION " boot, pack map " CM_PACK_MAP_ID
                ", reset: %s, watchdog %u s\r\n",
                watchdog_reset_cause(), IWDG_TIMEOUT_MS / 1000u);
    const uint32_t clock_fault = backup_read(BACKUP_CLOCK_FAULT);
    if ((clock_fault & 0xffffff00u) == BACKUP_CLOCK_FAULT_MAGIC) {
        backup_write(BACKUP_CLOCK_FAULT, 0);
        std::printf("# clock fault: previous boot failed at stage %" PRIu32 "\r\n", clock_fault & 0xffu);
    }
    s_fault_pc = backup_read(BACKUP_HARD_FAULT);
    backup_write(BACKUP_HARD_FAULT, 0);
    if (!can_rx_start())
        std::printf("# CAN start FAILED\r\n");
    lcd_init();
    s_boot.start_ms = uptime_ms();
    ui_create(); // own screen, shown once the animation ends
    s_boot.ui_built_ms = uptime_ms() - s_boot.start_ms;
    const char *cause = watchdog_reset_cause();
    const bool fault_reset = std::strcmp(cause, "watchdog") == 0 || std::strcmp(cause, "software") == 0;
    boot_screen_start(ui_screen(), k_boot_anim_after_fault_reset || !fault_reset);
    input_init();
    can_rx_stats_t cs;
    can_rx_stats(&cs);
    s_boot.can0 = cs.received;
    s_boot.frames0 = lcd_frame_count();
    s_last_report_ms = s_last_ui_ms = s_boot.last_pass_ms = uptime_ms();
    if (!boot_screen_active())
        std::printf("# boot: %s reset, animation skipped, UI built in %" PRIu32 " ms\r\n", cause, s_boot.ui_built_ms);
}

void app_poll(void) {
    if (!s_soak.started) {
        s_soak.pass_start = profile_cycles();
        s_soak.started = true;
    } else {
        const uint32_t pass = profile_cycles() - s_soak.pass_start;
        soak_note(W_LOOP, s_soak.pass_start); // the previous pass, interrupts included
        s_soak.pass_start += pass;
        s_soak.period_cycles += pass;
        s_soak.passes++;
        if (pass < s_soak.min_pass)
            s_soak.min_pass = pass;
    }
    watchdog_kick();
    const bool booting = boot_screen_active();
    if (booting) {
        const uint32_t t = uptime_ms();
        if (t - s_boot.last_pass_ms > s_boot.max_gap_ms)
            s_boot.max_gap_ms = t - s_boot.last_pass_ms;
        s_boot.last_pass_ms = t;
    }
    while (g_watchdog_test_hang) {
        // bench test: set from the debugger; the IWDG resets the board
    }

    cm_frame_t f;
    while (can_rx_pop(&f)) {
        cm_model_apply(&g_model, &f);
        logger_can_frame(&f); // raw companion file, real frames only
        s_last_can_ms = f.t_ms;
        s_seen_can = true;
        if (g_dump_raw)
            dump_frame(&f);
    }

    const char *line;
    ui_event_t ev;
    while ((line = link_rx_line()) != nullptr) {
        if (parse_replay(line, &f)) {
            f.t_ms = uptime_ms();
            cm_model_apply(&g_model, &f);
            g_replay_frames = g_replay_frames + 1;
            s_last_replay_ms = f.t_ms;
            s_seen_replay = true;
        } else if (line[0] == 'T' && line[1] == ',') {
            // Clock from a browser: "T,<unix ms>".
            if (rtc_clock_set_unix_ms(std::strtoull(line + 2, nullptr, 10))) {
                char iso[24];
                rtc_clock_iso(iso, sizeof iso);
                std::printf("# RTC set to %s\r\n", iso);
                logger_rtc_set(uptime_ms());
            }
        } else if (serve_file_request(line)) {
            // session listing / file chunk for the ESP32
        } else if (input_parse_key_line(line, &ev)) {
            handle_event(ev, uptime_ms()); // bench control from the PC
        } else {
            g_replay_bad_lines = g_replay_bad_lines + 1;
        }
    }

    const uint32_t now = uptime_ms();
    const uint32_t t_files = profile_cycles();
    file_server_poll(now);
    soak_note(W_FILES, t_files);
    while (input_poll(now, &ev))
        handle_event(ev, now);

    const bool replay = s_seen_replay && now - s_last_replay_ms < 2000u;
    const uint32_t t_log = uptime_ms();
    const uint32_t c_log = profile_cycles();
    logger_poll(&g_model, now, replay);
    soak_note(W_SD, c_log);
    if (booting && uptime_ms() - t_log > s_boot.max_logger_ms)
        s_boot.max_logger_ms = uptime_ms() - t_log;

    if (s_ui_dirty || now - s_last_ui_ms >= 200u) {
        s_ui_dirty = false;
        s_last_ui_ms = now;
        can_rx_stats_t cs;
        ui_status_t st{};
        can_rx_stats(&cs);
        can_rx_bus_state(&st.can_rec, &st.can_lec, &st.can_error_passive, &st.can_bus_off);
        st.can_bitrate = cs.bitrate;
        st.can_running = cs.running;
        st.can_rx = cs.received;
        st.can_queue_drops = cs.queue_drops;
        st.can_fifo_lost = cs.fifo_lost;
        st.can_receiving = s_seen_can && now - s_last_can_ms < 1000u;
        st.replay_active = s_seen_replay && now - s_last_replay_ms < 2000u;
        st.replay_frames = g_replay_frames;
        st.link_rx_errors = g_link_rx_errors;
        st.link_rx_dropped_lines = g_link_rx_dropped_lines;
        st.link_tx_dropped_lines = g_link_tx_dropped_lines;
        st.marks = s_marks;
        st.fw_version = CM_FW_VERSION;
        st.fault_pc = s_fault_pc;
        ui_update(&g_model, now, &st);
    }
    const uint32_t t_lcd = uptime_ms();
    const uint32_t c_lcd = profile_cycles();
    lcd_poll();
    soak_note(W_LCD, c_lcd);
    if (booting && uptime_ms() - t_lcd > s_boot.max_lcd_ms)
        s_boot.max_lcd_ms = uptime_ms() - t_lcd;
    if (boot_screen_poll(uptime_ms()))
        boot_report(uptime_ms());

    // Format confirmed on the Settings page: let a frame and a snapshot show it
    // before the (blocking) format runs.
    if (ui_settings_take_format_request()) {
        logger_prepare_format(now);
        s_ui_dirty = true;
        s_last_snapshot_ms = now - 500u;
        s_format_at = now + 300u;
        s_format_pending = true;
    }
    if (s_format_pending && static_cast<int32_t>(now - s_format_at) >= 0) {
        s_format_pending = false;
        const bool ok = logger_format();
        std::printf("# SD format %s\r\n", ok ? "done" : "FAILED");
        ui_settings_format_done(ok);
        s_ui_dirty = true;
    }

    // Live snapshot for the ESP32 web view, twice a second (format: shared/cm_wire.h).
    if (now - s_last_snapshot_ms >= 500u) {
        static char line[3072];
        s_last_snapshot_ms = now;
        can_rx_stats_t cs;
        cm_wire_status_t ws{};
        uint32_t rec, lec;
        can_rx_stats(&cs);
        can_rx_bus_state(&rec, &lec, &ws.can_error_passive, &ws.can_bus_off);
        ws.can_bitrate = cs.bitrate;
        ws.can_receiving = s_seen_can && now - s_last_can_ms < 1000u;
        ws.replay = replay;
        ws.rec_state = static_cast<uint8_t>(logger_status()->state);
        ws.session = logger_status()->session;
        ws.rtc_valid = rtc_clock_valid();
        ws.fw_version = CM_FW_VERSION;
        const size_t n = cm_wire_snapshot(&g_model, now, &ws, line, sizeof line);
        if (n) {
            link_send(line, static_cast<uint32_t>(n));
            if (booting)
                s_boot.snapshots++;
        }
    }

    if (now - s_last_report_ms >= 1000u) {
        s_last_report_ms = now;
        can_rx_stats_t cs;
        can_rx_stats(&cs);
        if (!cs.running && !can_rx_start())
            std::printf("# CAN start FAILED\r\n");
        report(now);
        soak_report(now);
    }
}
