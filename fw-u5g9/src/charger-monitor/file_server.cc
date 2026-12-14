#include "file_server.hh"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "ff.h"

#include "board.hh"
#include "cm_file_protocol.h"
#include "cm_wire.h"
#include "link_uart.hh"
#include "logger.hh"
#include "sd_card.hh"

namespace {
/* Q1,LIST: every entry in one burst (protocol v1, kept for older ESP32s).
 * Q1,LIST,<start>: at most k_list_page entries from index <start>, then
 * L1,MORE,<next> or L1,END,<total>, so a large CMLOG never floods the
 * transmit queue and the ESP32 can check that no line was lost. */
constexpr unsigned long k_list_page = 32u;

FIL s_reader;
char s_reader_name[10];
uint32_t s_last_read_ms = 0, s_read_time_ms = 0;

void reply(const char *s) {
    link_send(s, static_cast<uint32_t>(std::strlen(s))); /* all or nothing; the ESP32 retries on timeout */
}

void error(const char *code, const char *detail) {
    char b[96];
    std::snprintf(b, sizeof b, "E1,%s,%s\n", code, detail);
    reply(b);
}

/* A card error. There is no card-detect pin, so while no session is open
 * nothing else touches the card: without this, a card swapped while idle
 * stayed "mounted" and listed as empty until reset (bench 1C, 14 December).
 * Hand the card back to detection, which remounts it 2 s later. While
 * recording, the logger's own writes detect a lost card, so a read error
 * here never ends a session. */
void card_error(FRESULT r, const char *detail) {
    if (logger_status()->state != LOG_RECORDING)
        sd_card_fault(r); /* also closes s_reader */
    else
        file_server_close();
    error("IO", detail);
}

/* Only session files: S0001.CSV / S0001.CAN. No paths, so no way out of CMLOG. */
bool valid_name(const char *n) {
    if (std::strlen(n) != 9 || n[0] != 'S' || n[5] != '.')
        return false;
    for (int i = 1; i < 5; i++)
        if (n[i] < '0' || n[i] > '9')
            return false;
    return std::strcmp(n + 6, "CSV") == 0 || std::strcmp(n + 6, "CAN") == 0;
}

bool is_open_session(const char *n) {
    const log_status_t *ls = logger_status();
    return ls->state == LOG_RECORDING && static_cast<unsigned long>(std::atoi(n + 1)) == ls->session;
}

void list(unsigned long start, bool paged) {
    DIR dir;
    FILINFO fi;
    char b[320]; /* fname can be 255 chars before validation */
    unsigned long index = 0, sent = 0;
    bool more = false;
    FRESULT r = f_opendir(&dir, "CMLOG");
    if (r == FR_OK) {
        while ((r = f_readdir(&dir, &fi)) == FR_OK && fi.fname[0]) {
            if (!valid_name(fi.fname))
                continue;
            if (fi.fsize == 0 && !is_open_session(fi.fname))
                continue; /* interrupted before its first sync: nothing to download */
            if (index++ < start)
                continue;
            if (paged && sent == k_list_page) {
                more = true;
                break;
            }
            std::snprintf(b, sizeof b, "L1,%s,%lu,%04u-%02u-%02uT%02u:%02u,%d\n", fi.fname,
                          static_cast<unsigned long>(fi.fsize), 1980u + (fi.fdate >> 9), (fi.fdate >> 5) & 15u,
                          fi.fdate & 31u, fi.ftime >> 11, (fi.ftime >> 5) & 63u,
                          static_cast<int>(is_open_session(fi.fname)));
            reply(b);
            sent++;
        }
        f_closedir(&dir);
    }
    if (r != FR_OK && r != FR_NO_PATH) { /* no CMLOG yet is an empty card, not an error */
        card_error(r, "CMLOG");
        return;
    }
    if (more)
        std::snprintf(b, sizeof b, "L1,MORE,%lu\n", start + sent);
    else
        std::snprintf(b, sizeof b, "L1,END,%lu\n", paged ? index : sent);
    reply(b);
}

size_t base64(const uint8_t *in, size_t n, char *out) {
    static constexpr char k[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t o = 0;
    for (size_t i = 0; i < n; i += 3) {
        const uint32_t v = (static_cast<uint32_t>(in[i]) << 16) |
                           (i + 1 < n ? static_cast<uint32_t>(in[i + 1]) << 8 : 0u) |
                           (i + 2 < n ? static_cast<uint32_t>(in[i + 2]) : 0u);
        out[o++] = k[(v >> 18) & 63u];
        out[o++] = k[(v >> 12) & 63u];
        out[o++] = i + 1 < n ? k[(v >> 6) & 63u] : '=';
        out[o++] = i + 2 < n ? k[v & 63u] : '=';
    }
    return o;
}

void read_chunk(const char *name, unsigned long offset, UINT size) {
    static uint8_t data[CM_FILE_MAX_BYTES];
    static char line[CM_FILE_REPLY_SIZE];
    const uint32_t start = uptime_ms();
    if (std::strcmp(name, s_reader_name) != 0) {
        file_server_close();
        char path[24];
        std::snprintf(path, sizeof path, "CMLOG/%s", name);
        const FRESULT r = f_open(&s_reader, path, FA_READ);
        if (r == FR_NO_FILE || r == FR_NO_PATH) {
            error("NOFILE", name);
            return;
        }
        if (r != FR_OK) {
            card_error(r, name);
            return;
        }
        std::strcpy(s_reader_name, name);
        s_read_time_ms = 0;
    }
    UINT got = 0;
    FRESULT r = f_tell(&s_reader) == offset ? FR_OK : f_lseek(&s_reader, offset);
    if (r == FR_OK)
        r = f_read(&s_reader, data, size, &got);
    s_last_read_ms = uptime_ms();
    s_read_time_ms += s_last_read_ms - start;
    if (r != FR_OK) {
        card_error(r, name);
        return;
    }
    int n = std::snprintf(line, sizeof line, "D1,%s,%lu,%u,%08lX,", name, offset, got,
                          static_cast<unsigned long>(cm_crc32(data, got)));
    n += static_cast<int>(base64(data, got, line + n));
    line[n++] = '\n';
    link_send(line, static_cast<uint32_t>(n));
    if (!got) {
        std::printf("# download %s EOF at %lu bytes, FatFs open/seek/read %lu ms\r\n", name, offset,
                    static_cast<unsigned long>(s_read_time_ms));
        file_server_close();
    }
}
} // namespace

void file_server_close(void) {
    if (s_reader_name[0]) {
        f_close(&s_reader);
        s_reader_name[0] = '\0';
    }
}

const char *file_server_open_name(void) {
    return s_reader_name;
}

void file_server_poll(uint32_t now) {
    if (s_reader_name[0] && now - s_last_read_ms >= 3000u)
        file_server_close(); /* client cancelled or ESP32 restarted */
}

bool file_server_handle(const char *line) {
    if (std::strncmp(line, "Q1,", 3) != 0)
        return false;
    if (sd_card_info()->state != SD_READY) {
        error("NOCARD", "-");
        return true;
    }
    if (std::strcmp(line + 3, "LIST") == 0) {
        list(0, false);
        return true;
    }
    if (std::strncmp(line + 3, "LIST,", 5) == 0) {
        char *end = nullptr;
        const unsigned long start = std::strtoul(line + 8, &end, 10);
        if (end == line + 8 || *end) {
            error("BADREQ", "-");
            return true;
        }
        list(start, true);
        return true;
    }
    char name[16];
    unsigned long offset = 0, size = CM_FILE_DEFAULT_BYTES;
    int pos = 0;
    if (std::sscanf(line + 3, "READ,%12[^,],%lu%n", name, &offset, &pos) != 2 || !valid_name(name)) {
        error("BADREQ", "-");
        return true;
    }
    const char *suffix = line + 3 + pos;
    if (*suffix) {
        int end = 0;
        if (std::sscanf(suffix, ",%lu%n", &size, &end) != 1 || suffix[end] || !size || size > CM_FILE_MAX_BYTES) {
            error("BADREQ", "-");
            return true;
        }
    }
    if (is_open_session(name)) {
        error("BUSY", name); /* still being recorded: download when the session closes */
        return true;
    }
    read_chunk(name, offset, static_cast<UINT>(size));
    return true;
}
