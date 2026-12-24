/* Session logging (logger.cc, sd_card.cc, diskio.cc) and session file transfers
 * (file_server.cc) on the real FatFs over a RAM disk.
 *
 * Each test runs in its own process, so the firmware's static state starts
 * clean, as after a boot:
 *   session    session start, charge-state loss, 5 min close, file format,
 *              next session, Q1 LIST paging and READ, error replies
 *   powerloss  records, then saves the disk image without closing (power cut)
 *   reboot     reopens that image: incomplete file readable, numbering
 *   prune      card short of space: oldest closed session deleted, never the
 *              open one or the one being downloaded
 *   full       a card full of other data: no thrash of empty session files
 *   retry      failed blocks are retried; a card that keeps failing ends the session
 *   rawcan     the .CAN companion: only frames from the session itself
 *   format     recording closes, the state shows, then the card is empty
 *   swap       card swapped while idle: LIST and READ report IO and the card
 *              is remounted, instead of an empty list until reset */
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "board.hh"
#include "cm_model.h"
#include "cm_wire.h"
#include "ff.h"
#include "file_server.hh"
#include "hal/storage.hh"
#include "link_uart.hh"
#include "logger.hh"
#include "rtc_clock.hh"
#include "sd_card.hh"
#include "settings.hh"
#include "watchdog.hh"
#include <gtest/gtest.h>

namespace {

constexpr uint32_t k_sectors = 81920u; /* 40 MiB: FAT32 with 512-byte clusters needs > 65525 clusters */
constexpr uint32_t k_mib = 1024u * 1024u;
constexpr uint32_t k_step_ms = 50u;
constexpr char k_image[] = "powerloss.img";

uint8_t *s_disk = nullptr;
uint32_t s_now = 0;
cm_model_t s_model{};
settings_t s_settings{};
char s_tx[1u << 16]{};
size_t s_tx_len = 0;
FATFS s_setup_fs{};
unsigned s_fail_blocks = 0; /* transfers still to fail */
bool s_swapped = false;     /* card pulled and reinserted: unusable until initialised again */

} // namespace

/* ---- fakes for the hardware and the rest of the firmware ------------------ */
uint32_t uptime_ms() {
    return s_now;
}

static bool block_fails();

uint32_t sdmmc_init() {
    s_swapped = false;
    return k_sectors;
}

bool sdmmc_ready() {
    return true;
}

bool sdmmc_recover() {
    return !s_swapped;
}

static bool block_fails() {
    return s_fail_blocks && s_fail_blocks--;
}

bool sdmmc_read(uint32_t sector, uint8_t *data) {
    if (sector >= k_sectors || s_swapped || block_fails()) {
        return false;
    }
    std::memcpy(data, s_disk + static_cast<size_t>(sector) * 512u, 512u);
    return true;
}

bool sdmmc_write(uint32_t sector, const uint8_t *data) {
    if (sector >= k_sectors || s_swapped || block_fails()) {
        return false;
    }
    std::memcpy(s_disk + static_cast<size_t>(sector) * 512u, data, 512u);
    return true;
}

void watchdog_kick() {}

const settings_t *settings_get() {
    return &s_settings;
}

bool rtc_clock_valid() {
    return false;
}

uint32_t rtc_clock_unix() {
    return 0;
}

void rtc_clock_iso(char *buf, size_t size) {
    if (size) {
        buf[0] = '\0';
    }
}

bool link_send(const char *ptr, uint32_t len) {
    EXPECT_TRUE(s_tx_len + len < sizeof s_tx);
    std::memcpy(s_tx + s_tx_len, ptr, len);
    s_tx_len += len;
    s_tx[s_tx_len] = '\0';
    return true;
}

bool link_send_diag(const char *ptr, uint32_t len) {
    (void)ptr;
    (void)len;
    return true;
}

namespace {

/* ---- driving the firmware ----------------------------------------------- */
/* Advance time in main-loop passes. status/charge: BMS status (0x200) and
 * charge-state (0x203) frames keep arriving. */
void run(uint32_t ms, bool status, bool charge) {
    for (uint32_t t = 0; t < ms; t += k_step_ms) {
        s_now += k_step_ms;
        if (status) {
            s_model.bms_status_rx.last_ms = s_now;
            s_model.bms_status_rx.count++;
        }
        if (charge) {
            s_model.bms_charge_rx.last_ms = s_now;
            s_model.bms_charge_rx.count++;
            s_model.charge_state = 1; /* CV */
        }
        logger_poll(&s_model, s_now, true);
        file_server_poll(s_now);
    }
}

const char *request(const char *line) {
    s_tx_len = 0;
    s_tx[0] = '\0';
    EXPECT_TRUE(file_server_handle(line));
    return s_tx;
}

void expect_reply(const char *line, const char *want) {
    const char *got = request(line);
    if (std::strcmp(got, want) != 0) {
        std::fprintf(stderr, "%s -> %s (want %s)\n", line, got, want);
        ASSERT_TRUE(!"unexpected reply");
    }
}

/* ---- disk helpers --------------------------------------------------------- */
void format_disk() {
    static BYTE work[16384];
    const MKFS_PARM opt{FM_FAT32, 0, 0, 0, 512};
    s_disk = static_cast<uint8_t *>(std::calloc(k_sectors, 512u));
    ASSERT_TRUE(s_disk);
    ASSERT_TRUE(f_mkfs("", &opt, work, sizeof work) == FR_OK);
}

void make_file(const char *path, uint32_t size) {
    static BYTE block[65536];
    FIL f;
    UINT n;
    std::memset(block, 'x', sizeof block);
    ASSERT_TRUE(f_open(&f, path, FA_CREATE_ALWAYS | FA_WRITE) == FR_OK);
    while (size) {
        const UINT k = size < sizeof block ? size : static_cast<UINT>(sizeof block);
        ASSERT_TRUE(f_write(&f, block, k, &n) == FR_OK && n == k);
        size -= k;
    }
    ASSERT_TRUE(f_close(&f) == FR_OK);
}

/* Pre-populate the card before the firmware mounts it. */
void setup_mount() {
    ASSERT_TRUE(f_mount(&s_setup_fs, "", 1) == FR_OK);
    FRESULT r = f_mkdir("CMLOG");
    ASSERT_TRUE(r == FR_OK || r == FR_EXIST);
}

void setup_unmount() {
    f_mount(nullptr, "", 0);
}

bool exists(const char *path) {
    FILINFO fi;
    return f_stat(path, &fi) == FR_OK;
}

uint64_t free_bytes() {
    DWORD clusters;
    FATFS *fs;
    EXPECT_TRUE(f_getfree("", &clusters, &fs) == FR_OK);
    return static_cast<uint64_t>(clusters) * fs->csize * 512u;
}

/* Fill the card with a file the logger may not delete, leaving `left` free. */
void fill_to(uint64_t left) {
    const uint64_t now_free = free_bytes();
    ASSERT_TRUE(now_free > left + 64u * 1024u);
    make_file("FILL.BIN", static_cast<uint32_t>(now_free - left));
}

char *read_file(const char *path, size_t *size) {
    FIL f;
    UINT n;
    EXPECT_TRUE(f_open(&f, path, FA_READ) == FR_OK);
    *size = static_cast<size_t>(f_size(&f));
    char *buf = static_cast<char *>(std::malloc(*size + 1));
    EXPECT_TRUE(buf);
    EXPECT_TRUE(f_read(&f, buf, static_cast<UINT>(*size), &n) == FR_OK && n == *size);
    f_close(&f);
    buf[*size] = '\0';
    return buf;
}

/* ---- Q1,READ download with base64 and CRC checks ----------------------- */
int b64(char c) {
    if (c >= 'A' && c <= 'Z') {
        return c - 'A';
    }
    if (c >= 'a' && c <= 'z') {
        return c - 'a' + 26;
    }
    if (c >= '0' && c <= '9') {
        return c - '0' + 52;
    }
    return c == '+' ? 62 : c == '/' ? 63 : -1;
}

size_t unbase64(const char *in, uint8_t *out) {
    size_t n = 0;
    for (; in[0] && in[0] != '\n'; in += 4) {
        const int a = b64(in[0]), b = b64(in[1]), c = b64(in[2]), d = b64(in[3]);
        EXPECT_TRUE(a >= 0 && b >= 0);
        out[n++] = static_cast<uint8_t>(a << 2 | b >> 4);
        if (in[2] != '=') {
            out[n++] = static_cast<uint8_t>(b << 4 | c >> 2);
        }
        if (in[3] != '=') {
            out[n++] = static_cast<uint8_t>(c << 6 | d);
        }
    }
    return n;
}

uint8_t *download(const char *name, size_t *size, bool paired = false) {
    size_t cap = 1u << 16, len = 0;
    uint8_t *out = static_cast<uint8_t *>(std::malloc(cap));
    const char *pending = nullptr;
    for (;;) {
        char q[64], prefix[48];
        const char *r = pending;
        pending = nullptr;
        if (!r) {
            std::snprintf(q, sizeof q, "Q1,READ,%s,%zu,3072", name, len);
            r = request(q);
            if (paired && len) {
                // The ESP32 sends two requests before consuming either reply.
                pending = s_tx + s_tx_len;
                std::snprintf(q, sizeof q, "Q1,READ,%s,%zu,3072", name, len + 3072);
                EXPECT_TRUE(file_server_handle(q));
                EXPECT_TRUE(s_tx_len < 16384u);
            }
        }
        std::snprintf(prefix, sizeof prefix, "D1,%s,%zu,", name, len);
        EXPECT_TRUE(std::strncmp(r, prefix, std::strlen(prefix)) == 0);
        char *p;
        const unsigned long n = std::strtoul(r + std::strlen(prefix), &p, 10);
        EXPECT_TRUE(*p == ',');
        const unsigned long crc = std::strtoul(p + 1, &p, 16);
        EXPECT_TRUE(*p == ',' && n <= 3072u);
        if (len + 3072u > cap) {
            out = static_cast<uint8_t *>(std::realloc(out, cap *= 2));
        }
        const size_t got = unbase64(p + 1, out + len);
        EXPECT_TRUE(got == n && cm_crc32(out + len, got) == crc);
        if (!n) {
            break;
        }
        len += n;
        if (n < 3072u)
            pending = nullptr;
    }
    *size = len;
    return out;
}

/* ---- cm-log v1 checks ----------------------------------------------------- */
unsigned fields(const char *line, const char *end) {
    unsigned n = 1;
    for (; line < end; line++) {
        n += *line == ',';
    }
    return n;
}

struct LogSummary {
    unsigned lines, s_rows, marks;
    bool closed;
    bool has_charge_state;
    char close_reason[32];
};

/* Checks the structure of a session file and returns what it saw. */
LogSummary check_log(const char *text, size_t size) {
    LogSummary s{};
    unsigned cols = 0;
    unsigned long last_t = 0;
    bool schema = false, rtc = false;
    EXPECT_TRUE(size && text[size - 1] == '\n'); /* whole records only, even when incomplete */
    for (const char *line = text; line < text + size;) {
        const char *end = static_cast<const char *>(std::memchr(line, '\n', static_cast<size_t>(text + size - line)));
        EXPECT_TRUE(end);
        s.lines++;
        EXPECT_TRUE(!s.closed); /* nothing after the close record */
        if (line[0] == 'H') {
            EXPECT_TRUE(s.s_rows == 0);
            schema |= std::strncmp(line, "H,schema,cm-log,1\n", 18) == 0;
            rtc |= std::strncmp(line, "H,rtc_valid,0\n", 14) == 0;
            if (std::strncmp(line, "H,columns,", 10) == 0) {
                cols = fields(line, end) - 2;
            }
        } else {
            EXPECT_TRUE(line[0] == 'S' || line[0] == 'E' || line[0] == 'C');
            EXPECT_TRUE(line[1] == ',');
            const unsigned long t = std::strtoul(line + 2, nullptr, 10);
            EXPECT_TRUE(t >= last_t); /* t_ms is monotonic */
            last_t = t;
            if (line[0] == 'S') {
                EXPECT_TRUE(cols && fields(line, end) == cols);
                s.s_rows++;
            } else if (line[0] == 'E') {
                const char *type = std::strchr(line + 2, ',') + 1;
                if (std::strncmp(type, "MARK,", 5) == 0) {
                    s.marks++;
                }
                if (std::strncmp(type, "CHARGE_STATE,CV\n", 16) == 0) {
                    s.has_charge_state = true;
                }
            } else {
                s.closed = true;
                const char *reason = line + 2 + std::strcspn(line + 2, ",") + 1; /* after t */
                EXPECT_TRUE(std::strncmp(reason, "clean,", 6) == 0);
                reason += 6;
                const size_t k = std::strcspn(reason, ",");
                EXPECT_TRUE(k < sizeof s.close_reason);
                std::memcpy(s.close_reason, reason, k);
                const char *rec = std::strstr(line, ",records=");
                EXPECT_TRUE(rec && rec < end);
                EXPECT_TRUE(std::strtoul(rec + 9, nullptr, 10) == s.lines); /* the C record counts every line */
                EXPECT_TRUE(std::strstr(line, ",dropped=0,") && std::strstr(line, ",dropped=0,") < end);
            }
        }
        line = end + 1;
    }
    EXPECT_TRUE(schema && rtc && cols == 215);
    return s;
}

bool contains_line(const char *text, const char *needle) {
    return std::strstr(text, needle) != nullptr;
}

/* ---- modes ------------------------------------------------------------- */
void session_mode() {
    format_disk();

    /* Card mounted, no BMS data: waiting, no session file. */
    run(2000, false, false);
    ASSERT_TRUE(logger_status()->state == LOG_WAITING);
    ASSERT_TRUE(!exists("CMLOG/S0001.CSV"));

    /* The first fresh BMS status starts session 1. */
    run(10000, true, true);
    ASSERT_TRUE(logger_status()->state == LOG_RECORDING && logger_status()->session == 1);
    ASSERT_TRUE(logger_mark(s_now) == 1);

    /* Charge-state frames stop but BMS status continues: same session. */
    run(6u * 60u * 1000u, true, false);
    ASSERT_TRUE(logger_status()->state == LOG_RECORDING && logger_status()->session == 1);

    /* BMS silent: still open just short of 5 min, closed just after. The last
     * status reads fresh for CM_TIMEOUT_FAST_MS after it arrived. */
    run(300000u - 1000u, false, false);
    ASSERT_TRUE(logger_status()->state == LOG_RECORDING);
    run(2000, false, false);
    ASSERT_TRUE(logger_status()->state == LOG_WAITING && logger_status()->session == 1);

    size_t n, dn;
    char *text = read_file("CMLOG/S0001.CSV", &n);
    const LogSummary s = check_log(text, n);
    ASSERT_TRUE(s.closed && std::strcmp(s.close_reason, "bms_silent_5min") == 0);
    ASSERT_TRUE(s.marks == 1 && s.has_charge_state);
    ASSERT_TRUE(s.s_rows >= 660 && s.s_rows <= 680); /* ~10 s + 360 s + 300 s at 1 Hz */

    /* Download over the link: byte-identical, every chunk CRC-checked. */
    uint8_t *got = download("S0001.CSV", &dn);
    ASSERT_TRUE(dn == n && std::memcmp(got, text, n) == 0);
    std::free(got);
    got = download("S0001.CSV", &dn, true);
    ASSERT_TRUE(dn == n && std::memcmp(got, text, n) == 0);
    std::free(got);
    std::free(text);

    /* The next fresh status opens session 2. */
    run(3000, true, false);
    ASSERT_TRUE(logger_status()->state == LOG_RECORDING && logger_status()->session == 2);

    /* Error replies. */
    expect_reply("Q1,READ,S0002.CSV,0,3072", "E1,BUSY,S0002.CSV\n");
    expect_reply("Q1,READ,S0099.CSV,0", "E1,NOFILE,S0099.CSV\n");
    expect_reply("Q1,READ,../S0001.CSV,0", "E1,BADREQ,-\n");
    expect_reply("Q1,READ,S0001.TXT,0", "E1,BADREQ,-\n");
    expect_reply("Q1,READ,S0001.CSV,0,3073", "E1,BADREQ,-\n");
    expect_reply("Q1,LIST,x", "E1,BADREQ,-\n");
    ASSERT_TRUE(!file_server_handle("T,123"));

    /* Listing: 40 more closed sessions and one empty (interrupted) file. */
    for (unsigned i = 100; i < 140; i++) {
        char path[24];
        std::snprintf(path, sizeof path, "CMLOG/S%04u.CSV", i);
        make_file(path, 10);
    }
    make_file("CMLOG/S0150.CSV", 0);
    make_file("CMLOG/NOTES.TXT", 10);

    /* S0001 closed, S0002 open (still 0 bytes, listed because it is open),
     * S0100-S0139; S0150 (empty) and NOTES.TXT are never listed. */
    const unsigned total = 42;
    char seen[200]{};
    unsigned listed = 0;
    unsigned long start = 0;
    for (int page = 0; page < 2; page++) {
        char q[32];
        std::snprintf(q, sizeof q, "Q1,LIST,%lu", start);
        const char *r = request(q);
        unsigned entries = 0;
        for (const char *l = r; *l; l = std::strchr(l, '\n') + 1) {
            if (std::strncmp(l, "L1,MORE,", 8) == 0) {
                ASSERT_TRUE(page == 0 && entries == 32 && std::strtoul(l + 8, nullptr, 10) == 32);
                start = 32;
            } else if (std::strncmp(l, "L1,END,", 7) == 0) {
                ASSERT_TRUE(page == 1 && entries == total - 32 && std::strtoul(l + 7, nullptr, 10) == total);
            } else {
                unsigned num, open;
                char ext[4];
                unsigned long size;
                ASSERT_TRUE(std::sscanf(l, "L1,S%4u.%3s", &num, ext) == 2);
                const char *f = l;
                for (int k = 0; k < 4; k++) {
                    f = std::strchr(f, ',') + 1; /* L1, name, size, date, open */
                }
                size = std::strtoul(std::strchr(l + 3, ',') + 1, nullptr, 10);
                open = static_cast<unsigned>(std::atoi(f));
                ASSERT_TRUE(num < sizeof seen && !seen[num]);
                seen[num] = 1;
                ASSERT_TRUE(num != 150);
                ASSERT_TRUE(open == (num == 2 ? 1u : 0u));
                ASSERT_TRUE(size > 0 || num == 2);
                entries++;
                listed++;
            }
        }
    }
    ASSERT_TRUE(listed == total);

    /* The original unpaged form returns everything at once. */
    const char *all = request("Q1,LIST");
    unsigned count = 0;
    for (const char *l = all; *l; l = std::strchr(l, '\n') + 1) {
        count += std::strncmp(l, "L1,S", 4) == 0;
    }
    ASSERT_TRUE(count == total && contains_line(all, "L1,END,42\n"));
}

void powerloss_mode() {
    format_disk();
    run(1000, false, false);
    run(12000, true, true); /* syncs at 5 s and 10 s into the session */
    ASSERT_TRUE(logger_status()->state == LOG_RECORDING && logger_status()->session == 1);
    /* Power cut: the card keeps whatever reached it. No close. */
    std::FILE *f = std::fopen(k_image, "wb");
    ASSERT_TRUE(f && std::fwrite(s_disk, 512u, k_sectors, f) == k_sectors);
    std::fclose(f);
}

void reboot_mode() {
    s_disk = static_cast<uint8_t *>(std::malloc(static_cast<size_t>(k_sectors) * 512u));
    std::FILE *f = std::fopen(k_image, "rb");
    ASSERT_TRUE(s_disk && f && std::fread(s_disk, 512u, k_sectors, f) == k_sectors);
    std::fclose(f);

    run(1000, false, false);
    ASSERT_TRUE(logger_status()->state == LOG_WAITING);

    /* The interrupted session reads as incomplete: whole records, no C line,
     * up to the last 5 s sync. */
    size_t n, dn;
    char *text = read_file("CMLOG/S0001.CSV", &n);
    const LogSummary s = check_log(text, n);
    ASSERT_TRUE(!s.closed && s.s_rows >= 9 && s.s_rows <= 11);
    uint8_t *got = download("S0001.CSV", &dn);
    ASSERT_TRUE(dn == n && std::memcmp(got, text, n) == 0);
    ASSERT_TRUE(contains_line(request("Q1,LIST,0"), ",0\nL1,END,1\n")); /* listed, not open */

    /* A later file left by an earlier power loss: numbering continues above it. */
    make_file("CMLOG/S0007.CSV", 100);
    run(2000, true, false);
    ASSERT_TRUE(logger_status()->state == LOG_RECORDING && logger_status()->session == 8);
    std::free(got);
    std::free(text);
    std::remove(k_image);
}

void prune_mode() {
    format_disk();
    setup_mount();
    make_file("CMLOG/S0001.CSV", 8u * k_mib);
    make_file("CMLOG/S0001.CAN", 1u * k_mib);
    make_file("CMLOG/S0002.CSV", 8u * k_mib);
    make_file("CMLOG/S0002.CAN", 1u * k_mib);
    make_file("CMLOG/S0003.CSV", 8u * k_mib);
    setup_unmount();

    /* A fresh FAT32 card has no stored free count: wait for the background count. */
    for (int i = 0; i < 200 && !sd_card_info()->free_known; i++) {
        run(k_step_ms, false, false);
    }
    ASSERT_TRUE(logger_status()->state == LOG_WAITING && sd_card_info()->free_known);

    /* The ESP32 starts downloading the oldest session, S0001. */
    ASSERT_TRUE(std::strncmp(request("Q1,READ,S0001.CSV,0,3072"), "D1,S0001.CSV,0,3072,", 20) == 0);

    /* Something else fills the card to 3 MiB free, under the 4 MiB reserve. */
    fill_to(3u * k_mib);

    /* Record with the download still active (one chunk a second). */
    for (int i = 0; i < 8; i++) {
        run(1000, true, false);
        request("Q1,READ,S0001.CSV,0,3072");
    }
    ASSERT_TRUE(logger_status()->state == LOG_RECORDING && logger_status()->session == 4);
    /* S0001 is being downloaded, so S0002 (CSV and CAN) went instead. */
    ASSERT_TRUE(exists("CMLOG/S0001.CSV") && exists("CMLOG/S0001.CAN"));
    ASSERT_TRUE(!exists("CMLOG/S0002.CSV") && !exists("CMLOG/S0002.CAN"));
    ASSERT_TRUE(exists("CMLOG/S0003.CSV") && exists("CMLOG/S0004.CSV"));

    /* Short again, and the only other session is the open one: nothing goes. */
    ASSERT_TRUE(f_unlink("CMLOG/S0003.CSV") == FR_OK);
    ASSERT_TRUE(f_unlink("FILL.BIN") == FR_OK);
    fill_to(3u * k_mib);
    for (int i = 0; i < 8; i++) {
        run(1000, true, false);
        request("Q1,READ,S0001.CSV,0,3072");
    }
    ASSERT_TRUE(logger_status()->state == LOG_RECORDING && logger_status()->session == 4);
    ASSERT_TRUE(exists("CMLOG/S0001.CSV") && exists("CMLOG/S0004.CSV"));

    /* The download stops (3 s idle closes it): now S0001 can go. */
    run(10000, true, false);
    ASSERT_TRUE(!exists("CMLOG/S0001.CSV") && !exists("CMLOG/S0001.CAN"));
    ASSERT_TRUE(exists("CMLOG/S0004.CSV") && logger_status()->state == LOG_RECORDING);

    /* Close the session and check that both deletions were logged. */
    run(301000, false, false);
    ASSERT_TRUE(logger_status()->state != LOG_RECORDING);
    size_t n;
    char *text = read_file("CMLOG/S0004.CSV", &n);
    const LogSummary s = check_log(text, n);
    ASSERT_TRUE(s.closed && std::strcmp(s.close_reason, "bms_silent_5min") == 0);
    ASSERT_TRUE(contains_line(text, ",PRUNED,S0002\n") && contains_line(text, ",PRUNED,S0001\n"));
    ASSERT_TRUE(!contains_line(text, ",PRUNED,S0004\n"));
    std::free(text);
}

unsigned session_files(unsigned *empty) {
    DIR dir;
    FILINFO fi;
    unsigned n = 0;
    *empty = 0;
    if (f_opendir(&dir, "CMLOG") != FR_OK) {
        return 0;
    }
    while (f_readdir(&dir, &fi) == FR_OK && fi.fname[0]) {
        n++;
        *empty += fi.fsize == 0;
    }
    f_closedir(&dir);
    return n;
}

void full_mode() {
    format_disk();
    setup_mount();
    fill_to(32u * 1024u); /* the card is full of data the logger may not delete */
    setup_unmount();

    run(1000, false, false);
    /* 10 min of BMS data: one session fills the rest of the card, then the
     * logger stops instead of creating a new (empty) file every pass. */
    run(10u * 60u * 1000u, true, false);
    unsigned empty;
    const unsigned files = session_files(&empty);
    const log_status_t *st = logger_status();
    std::printf("full card: state %d, session %lu, %u session files, %u empty, S0001 %s\n", static_cast<int>(st->state),
                static_cast<unsigned long>(st->session), files, empty, exists("CMLOG/S0001.CSV") ? "kept" : "deleted");
    ASSERT_TRUE(st->state == LOG_CARD_FULL && st->session == 1);
    ASSERT_TRUE(files == 1 && empty == 0 && exists("CMLOG/S0001.CSV"));
}

void retry_mode() {
    format_disk();
    run(3000, true, true);
    ASSERT_TRUE(logger_status()->state == LOG_RECORDING && logger_status()->session == 1);

    /* Two failures in a row, at various points of the write pattern: nothing is lost. */
    for (int i = 0; i < 20; i++) {
        s_fail_blocks = 2;
        run(1350, true, true);
    }
    ASSERT_TRUE(logger_status()->state == LOG_RECORDING && logger_status()->session == 1);

    /* A block that keeps failing ends the session, and a new one follows. */
    s_fail_blocks = 1000;
    run(1500, true, true);
    ASSERT_TRUE(logger_status()->state == LOG_CARD_ERROR);
    s_fail_blocks = 0;
    run(3000, true, true);
    ASSERT_TRUE(logger_status()->state == LOG_RECORDING && logger_status()->session == 2);

    size_t n;
    char *text = read_file("CMLOG/S0001.CSV", &n);
    const LogSummary s = check_log(text, n);
    ASSERT_TRUE(!s.closed && s.s_rows >= 25);
    std::free(text);
}

void rawcan_mode() {
    format_disk();
    s_settings.raw_can_capture = true;
    run(1000, false, false);
    run(k_step_ms, true, false);
    ASSERT_TRUE(logger_status()->state == LOG_RECORDING && logger_status()->raw_can);
    const uint32_t start = s_now;
    cm_frame_t f{.id = 0x04020003, .ext = true, .dlc = 2, .data = {0xab, 0xcd}, .t_ms = start - 1};
    logger_can_frame(&f); /* received just before the session opened */
    f.t_ms = start + 7;
    logger_can_frame(&f);
    ASSERT_TRUE(logger_status()->can_frames == 1);
    run(6000, true, false);
    size_t n;
    char *text = read_file("CMLOG/S0001.CAN", &n);
    ASSERT_TRUE(std::strcmp(text, "H,schema,cm-can,1\nH,session,1\nH,columns,F,t_ms,id,ide,dlc,data\n"
                                  "F,7,04020003,E,2,ABCD\n") == 0);
    std::free(text);
}

void format_mode() {
    format_disk();
    run(3000, true, true);
    logger_prepare_format(s_now);
    ASSERT_TRUE(logger_status()->state == LOG_FORMATTING);
    size_t n;
    char *text = read_file("CMLOG/S0001.CSV", &n);
    const LogSummary s = check_log(text, n);
    ASSERT_TRUE(s.closed && std::strcmp(s.close_reason, "format") == 0);
    std::free(text);
    run(500, true, true); /* fresh BMS data must not start a session on a card about to be wiped */
    ASSERT_TRUE(logger_status()->state == LOG_FORMATTING);
    ASSERT_TRUE(logger_format() && logger_status()->state == LOG_WAITING);
    ASSERT_TRUE(!exists("CMLOG/S0001.CSV"));
    run(1000, true, true);
    ASSERT_TRUE(logger_status()->state == LOG_RECORDING && logger_status()->session == 1);
}

/* Bench 1C, 14 December: a card swapped while the logger waits is not noticed
 * (no card-detect pin). The file server must report the failure and have the
 * card remounted, not list an empty card until the next reset. */
void swap_mode() {
    format_disk();
    setup_mount();
    make_file("CMLOG/S0001.CSV", 3000);
    for (int i = 2; i <= 20; i++) { /* the bench card held 24: more than one directory sector */
        char path[24];
        std::snprintf(path, sizeof path, "CMLOG/S%04d.CSV", i);
        make_file(path, 5000);
    }
    setup_unmount();
    run(10000, false, false);
    ASSERT_TRUE(logger_status()->state == LOG_WAITING);
    ASSERT_TRUE(sd_card_info()->free_known); /* free-space scan done: nothing touches the idle card */

    /* Swap while idle (on the bench, nothing had listed the card since boot,
     * so FatFs did not hold the directory sector), then list: an IO error, never an empty list. */
    s_swapped = true;
    run(3000, false, false);
    const char *r = request("Q1,LIST,0");
    if (std::strstr(r, "L1,END") || !std::strstr(r, "E1,IO,CMLOG\n")) {
        std::fprintf(stderr, "LIST after swap -> %s", r);
        ASSERT_TRUE(!"a swapped card must not list as empty or short");
    }
    run(2500, false, false); /* the 2 s retry remounts the card */
    ASSERT_TRUE(logger_status()->state == LOG_WAITING);
    ASSERT_TRUE(std::strstr(request("Q1,LIST,0"), "L1,END,20\n"));

    /* The same for a download: IO, then the file reads after the remount. */
    s_swapped = true;
    expect_reply("Q1,READ,S0001.CSV,0,3072", "E1,IO,S0001.CSV\n");
    run(2500, false, false);
    ASSERT_TRUE(std::strncmp(request("Q1,READ,S0001.CSV,0,3072"), "D1,S0001.CSV,0,3000,", 20) == 0);

    /* A missing file is still NOFILE, and does not unmount the card. */
    expect_reply("Q1,READ,S0099.CSV,0,3072", "E1,NOFILE,S0099.CSV\n");
    ASSERT_TRUE(std::strstr(request("Q1,LIST,0"), "L1,END,20\n"));
}

} // namespace

/* Each test runs in its own process (gtest_add_tests under CTest), so the
 * firmware's static state starts clean, as after a boot. */
class Logger : public ::testing::Test {
protected:
    void SetUp() override { cm_model_init(&s_model); }
};

TEST_F(Logger, Session) {
    session_mode();
}
TEST_F(Logger, PowerLoss) {
    powerloss_mode();
}
TEST_F(Logger, Reboot) {
    reboot_mode();
}
TEST_F(Logger, Prune) {
    prune_mode();
}
TEST_F(Logger, Full) {
    full_mode();
}
TEST_F(Logger, Retry) {
    retry_mode();
}
TEST_F(Logger, RawCan) {
    rawcan_mode();
}
TEST_F(Logger, Format) {
    format_mode();
}
TEST_F(Logger, Swap) {
    swap_mode();
}
