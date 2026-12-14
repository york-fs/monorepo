#include "sd_card.hh"
#include "file_server.hh"

#include <cstdint>
#include <cstring>

#include "ff.h"

#include "board.hh"
#include "diskio.h" /* needs ff.h first */

namespace {
constexpr uint32_t k_retry_ms = 2000u;
constexpr uint32_t k_first_try_ms = 0u;  /* first pass: boot animation is black, so the mount stall is unseen */
constexpr uint32_t k_scan_sectors = 16u; /* 8 KB per main-loop pass while counting free space */

FATFS s_fs;
sd_info_t s_info{};
uint32_t s_next_try_ms = k_first_try_ms;

/* Background free-space count. FatFs's f_getfree() reads the whole FAT (or
 * exFAT bitmap) one sector at a time when the card has no stored free count:
 * over 10 s on a large card, blocking the display at boot (17/11/2026). This
 * counts it in 16 KB slices instead and hands the result back to FatFs, which
 * then keeps it up to date and stores it on the card (FAT32 FSINFO). */
struct {
    bool active;
    LBA_t sector, end;   /* next sector to read, one past the last */
    DWORD entries_left;  /* FAT entries / bitmap bits still to count */
    bool skip_first_two; /* FAT entries 0 and 1 are reserved */
    DWORD free;
} s_scan{};
alignas(4) BYTE s_scan_buf[k_scan_sectors * 512u];

void set_totals(void) {
    const uint64_t cluster = static_cast<uint64_t>(s_fs.csize) * 512u;
    s_info.total_bytes = static_cast<uint64_t>(s_fs.n_fatent - 2) * cluster;
    s_info.free_bytes = static_cast<uint64_t>(s_fs.free_clst) * cluster;
    s_info.exfat = s_fs.fs_type == FS_EXFAT;
}

void start_free_count(void) {
    s_info.free_known = false;
    s_scan.active = false;
    if (s_fs.free_clst <= s_fs.n_fatent - 2) { /* the card stored a valid count */
        s_info.free_known = true;
        set_totals();
        return;
    }
    s_scan.free = 0;
    s_scan.entries_left = s_fs.n_fatent;
    if (s_fs.fs_type == FS_FAT32) {
        s_scan.sector = s_fs.fatbase;
        s_scan.end = s_fs.fatbase + (s_fs.n_fatent + 127u) / 128u;
        s_scan.skip_first_two = true;
    } else if (s_fs.fs_type == FS_EXFAT) {
        s_scan.sector = s_fs.bitbase;
        s_scan.entries_left = s_fs.n_fatent - 2; /* one bit per cluster */
        s_scan.end = s_fs.bitbase + (s_scan.entries_left + 4095u) / 4096u;
        s_scan.skip_first_two = false;
    } else {
        /* FAT12/16: small cards, f_getfree is quick. */
        DWORD n = 0;
        FATFS *fs = nullptr;
        if (f_getfree("", &n, &fs) == FR_OK) {
            s_info.free_known = true;
            set_totals();
        }
        return;
    }
    s_info.total_bytes = static_cast<uint64_t>(s_fs.n_fatent - 2) * s_fs.csize * 512u;
    s_info.exfat = s_fs.fs_type == FS_EXFAT;
    s_scan.active = true;
}

void free_count_step(void) {
    LBA_t n = s_scan.end - s_scan.sector;
    if (n > k_scan_sectors)
        n = k_scan_sectors;
    if (disk_read(0, s_scan_buf, s_scan.sector, static_cast<UINT>(n)) != RES_OK) {
        s_scan.active = false;
        sd_card_fault(FR_DISK_ERR);
        return;
    }
    if (s_fs.fs_type == FS_FAT32) {
        const auto *e = reinterpret_cast<const DWORD *>(s_scan_buf);
        for (DWORD i = 0; i < n * 128u && s_scan.entries_left; i++, s_scan.entries_left--) {
            if (s_scan.skip_first_two && i < 2u)
                continue;
            if ((e[i] & 0x0FFFFFFFu) == 0u)
                s_scan.free++;
        }
        s_scan.skip_first_two = false;
    } else {
        for (DWORD i = 0; i < n * 512u && s_scan.entries_left; i++) {
            const BYTE b = s_scan_buf[i];
            for (unsigned bit = 0; bit < 8u && s_scan.entries_left; bit++, s_scan.entries_left--)
                if (!(b & (1u << bit)))
                    s_scan.free++;
        }
    }
    s_scan.sector += n;
    if (s_scan.sector >= s_scan.end || !s_scan.entries_left) {
        s_scan.active = false;
        s_fs.free_clst = s_scan.free;
        s_fs.fsi_flag |= 1u; /* FAT32: store it in FSINFO at the next sync, so the next boot is instant */
        s_info.free_known = true;
        set_totals();
    }
}

void try_mount(void) {
    const FRESULT r = f_mount(&s_fs, "", 1); /* 1 = mount now, which initialises the card */
    if (r == FR_OK) {
        s_info.state = SD_READY;
        s_info.last_fresult = 0;
        start_free_count();
    } else {
        f_mount(nullptr, "", 0);
        /* FR_NOT_READY / FR_DISK_ERR: no card. FR_NO_FILESYSTEM: card present but unformatted. */
        s_info.state = r == FR_NO_FILESYSTEM ? SD_ERROR : SD_NO_CARD;
        s_info.last_fresult = r;
    }
}
} // namespace

const sd_info_t *sd_card_info(void) {
    return &s_info;
}

void sd_card_refresh_free(void) {
    if (s_info.state != SD_READY || !s_info.free_known)
        return;
    DWORD free_clusters = 0;
    FATFS *fs = nullptr;
    /* Cheap now: FatFs tracks free_clst once it is known. */
    const FRESULT r = f_getfree("", &free_clusters, &fs);
    if (r != FR_OK) {
        sd_card_fault(r);
        return;
    }
    set_totals();
}

void sd_card_poll(uint32_t now) {
    if (s_info.state == SD_READY) {
        if (s_scan.active)
            free_count_step();
        return;
    }
    if (static_cast<int32_t>(now - s_next_try_ms) < 0)
        return;
    s_next_try_ms = now + k_retry_ms;
    try_mount();
}

void sd_card_fault(int fresult) {
    file_server_close();
    f_mount(nullptr, "", 0);
    s_scan.active = false;
    s_info.state = SD_ERROR;
    s_info.free_known = false;
    s_info.last_fresult = fresult;
    s_next_try_ms = uptime_ms() + k_retry_ms; /* not at once: a failing card would otherwise thrash */
}

bool sd_card_format(void) {
    static BYTE work[16384]; /* bigger work area = faster format */
    file_server_close();
    f_mount(nullptr, "", 0);
    s_scan.active = false;
    if (disk_initialize(0) & STA_NOINIT) {
        s_info.state = SD_NO_CARD;
        return false;
    }
    const MKFS_PARM opt{FM_FAT32 | FM_EXFAT, 0, 0, 0, 0}; /* FatFs picks exFAT only for large cards */
    const FRESULT r = f_mkfs("", &opt, work, sizeof work);
    s_info.last_fresult = r;
    try_mount();
    return r == FR_OK && s_info.state == SD_READY;
}
