/* FatFs adapter. Card failures do not prevent the monitor from booting. */
#include <cstdint>

#include "ff.h"

#include "diskio.h" /* needs ff.h first */
#include "hal/storage.hh"
#include "rtc_clock.hh"
#include "watchdog.hh"

namespace {
constexpr unsigned k_tries = 3;

DSTATUS s_status = STA_NOINIT;
uint32_t s_sectors = 0;

/* One CRC error or slow write must not end a recording. Kicks per attempt
 * (each bounded by the timeouts): a format or long scan is many blocks but
 * not a hang. */
template <typename F>
bool retry(F &&transfer) {
    for (unsigned n = 1;; n++) {
        watchdog_kick();
        if (transfer())
            return true;
        if (n == k_tries || !sdmmc_recover())
            return false;
    }
}
} // namespace

DSTATUS disk_status(BYTE pdrv) {
    return pdrv ? STA_NOINIT : s_status;
}

DSTATUS disk_initialize(BYTE pdrv) {
    if (pdrv)
        return STA_NOINIT;
    s_sectors = sdmmc_init();
    s_status = s_sectors ? 0 : STA_NOINIT | STA_NODISK;
    return s_status;
}

DRESULT disk_read(BYTE pdrv, BYTE *buff, LBA_t sector, UINT count) {
    if (pdrv || (s_status & STA_NOINIT))
        return RES_NOTRDY;
    for (UINT i = 0; i < count; i++, buff += 512, sector++) {
        if (!retry([&] {
                return sdmmc_read(static_cast<uint32_t>(sector), buff);
            }))
            return RES_ERROR;
    }
    return RES_OK;
}

DRESULT disk_write(BYTE pdrv, const BYTE *buff, LBA_t sector, UINT count) {
    if (pdrv || (s_status & STA_NOINIT))
        return RES_NOTRDY;
    for (UINT i = 0; i < count; i++, buff += 512, sector++) {
        if (!retry([&] {
                return sdmmc_write(static_cast<uint32_t>(sector), buff);
            }))
            return RES_ERROR;
    }
    return RES_OK;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buff) {
    if (pdrv || (s_status & STA_NOINIT))
        return RES_NOTRDY;
    switch (cmd) {
    case CTRL_SYNC:
        return sdmmc_ready() ? RES_OK : RES_ERROR;
    case GET_SECTOR_COUNT:
        *static_cast<LBA_t *>(buff) = s_sectors;
        return RES_OK;
    case GET_SECTOR_SIZE:
        *static_cast<WORD *>(buff) = 512;
        return RES_OK;
    case GET_BLOCK_SIZE:
        *static_cast<DWORD *>(buff) = 1; /* unknown erase block size */
        return RES_OK;
    default:
        return RES_PARERR;
    }
}

/* File timestamps: the RTC when it has been set, otherwise 2026-01-01 00:00. */
DWORD get_fattime(void) {
    const uint32_t s = rtc_clock_unix();
    if (!s)
        return (static_cast<DWORD>(2026 - 1980) << 25) | (1u << 21) | (1u << 16);
    /* Reuse the RTC calendar via the ISO string: simplest correct conversion. */
    char iso[24];
    rtc_clock_iso(iso, sizeof iso); /* YYYY-MM-DDTHH:MM:SSZ */
    const auto y =
        static_cast<unsigned>((iso[0] - '0') * 1000 + (iso[1] - '0') * 100 + (iso[2] - '0') * 10 + (iso[3] - '0'));
    const auto mo = static_cast<unsigned>((iso[5] - '0') * 10 + (iso[6] - '0'));
    const auto d = static_cast<unsigned>((iso[8] - '0') * 10 + (iso[9] - '0'));
    const auto h = static_cast<unsigned>((iso[11] - '0') * 10 + (iso[12] - '0'));
    const auto mi = static_cast<unsigned>((iso[14] - '0') * 10 + (iso[15] - '0'));
    const auto se = static_cast<unsigned>((iso[17] - '0') * 10 + (iso[18] - '0'));
    return (static_cast<DWORD>(y - 1980) << 25) | (static_cast<DWORD>(mo) << 21) | (static_cast<DWORD>(d) << 16) |
           (static_cast<DWORD>(h) << 11) | (static_cast<DWORD>(mi) << 5) | (se / 2);
}
