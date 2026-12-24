#include "hal.hh"
#include "sd_capacity.hh"
#include "storage.hh"
#include <cstring>

namespace {
constexpr uint32_t k_cmd_flags = SDMMC_STA_CCRCFAIL | SDMMC_STA_CTIMEOUT | SDMMC_STA_CMDREND | SDMMC_STA_CMDSENT;
constexpr uint32_t k_data_errors =
    SDMMC_STA_DCRCFAIL | SDMMC_STA_DTIMEOUT | SDMMC_STA_TXUNDERR | SDMMC_STA_RXOVERR | SDMMC_STA_DABORT;
constexpr uint32_t k_data_flags = k_data_errors | SDMMC_STA_DATAEND | SDMMC_STA_DBCKEND | SDMMC_STA_BUSYD0END;
constexpr uint32_t k_status_errors = 0xfdffe008u;
constexpr uint32_t k_clkcr_init = 60;                                              // 48 MHz / (2 * 60) = 400 kHz
constexpr uint32_t k_clkcr_data = SDMMC_CLKCR_HWFC_EN | SDMMC_CLKCR_WIDBUS_0 | 2u; // 4-bit, 12 MHz
constexpr uint32_t k_block_ms = 600;                                               // SDXC cards may be busy for 500 ms
constexpr uint32_t k_block_clocks = k_block_ms * 12000;
uint32_t s_rca;
uint32_t s_blocks;
bool s_block_addressed;

void delay_ms(uint32_t duration) {
    const auto start = uptime_ms();
    while (uptime_ms() - start < duration)
        __NOP();
}

enum class Reply { None, Status, Long, Ocr, Interface, Address };

bool command(unsigned index, uint32_t argument, Reply reply = Reply::Status, bool transfer = false) {
    if (!hal::wait(SDMMC1->STA, SDMMC_STA_CPSMACT, 0, 10))
        return false;
    SDMMC1->ICR = k_cmd_flags;
    SDMMC1->ARG = argument;
    const unsigned response = reply == Reply::None   ? 0
                              : reply == Reply::Long ? SDMMC_CMD_WAITRESP
                                                     : SDMMC_CMD_WAITRESP_0;
    SDMMC1->CMD = index | response | SDMMC_CMD_CPSMEN | (transfer ? SDMMC_CMD_CMDTRANS : 0);
    const auto start = uptime_ms();
    uint32_t status;
    do {
        status = SDMMC1->STA;
        if (uptime_ms() - start >= 100)
            return false;
    } while (!(status & k_cmd_flags) || (status & SDMMC_STA_CPSMACT));
    if (status & SDMMC_STA_CTIMEOUT)
        return false;
    if (reply == Reply::None)
        return status & SDMMC_STA_CMDSENT;
    if (reply == Reply::Ocr)
        return true; // ACMD41 returns R3 without a CRC.
    if ((status & SDMMC_STA_CCRCFAIL) || !(status & SDMMC_STA_CMDREND))
        return false;
    if (reply == Reply::Long)
        return true;
    if ((SDMMC1->RESPCMD & 63u) != index)
        return false;
    if (reply == Reply::Address)
        return !(SDMMC1->RESP1 & 0xe000);
    return reply != Reply::Status || !(SDMMC1->RESP1 & k_status_errors);
}

void reset_controller(uint32_t clkcr) {
    hal::set(RCC->AHB2RSTR1, RCC_AHB2RSTR1_SDMMC1RST);
    __DSB();
    hal::clear(RCC->AHB2RSTR1, RCC_AHB2RSTR1_SDMMC1RST);
    SDMMC1->CLKCR = clkcr;
    SDMMC1->POWER = SDMMC_POWER_PWRCTRL;
    delay_ms(3);
}

bool initialise() {
    hal::enable(RCC->AHB2ENR1, RCC_AHB2ENR1_SDMMC1EN);
    reset_controller(k_clkcr_init);
    if (!command(0, 0, Reply::None))
        return false;
    const bool v2 = command(8, 0x1aa, Reply::Interface);
    if (v2 && (SDMMC1->RESP1 & 0xfff) != 0x1aa)
        return false;
    const auto start = uptime_ms();
    do {
        if (!command(55, 0) || !command(41, (v2 ? 1u << 30 : 0) | 0x00ff8000, Reply::Ocr))
            return false;
        if (uptime_ms() - start > 1200)
            return false;
    } while (!(SDMMC1->RESP1 & (1u << 31)));
    s_block_addressed = SDMMC1->RESP1 & (1u << 30);
    if (!command(2, 0, Reply::Long) || !command(3, 0, Reply::Address))
        return false;
    s_rca = SDMMC1->RESP1 & 0xffff0000;
    if (!s_rca || !command(9, s_rca, Reply::Long))
        return false;

    // RESP1 carries CSD bits 127..96. Reject inconsistent addressing
    // before publishing capacity to FatFs or allowing any writes.
    const auto format = SDMMC1->RESP1 >> 30;
    const auto hi = SDMMC1->RESP2;
    const auto lo = SDMMC1->RESP3;
    s_blocks = hal::sdmmc::sectors(format, hi, lo, s_block_addressed);
    if (!s_blocks || !command(7, s_rca) || !sdmmc_ready())
        return false;
    if (!s_block_addressed && !command(16, 512))
        return false;
    if (!command(55, s_rca) || !command(6, 2))
        return false;
    SDMMC1->CLKCR = k_clkcr_data;
    return sdmmc_ready();
}

bool block(uint32_t sector, uint8_t *rx, const uint8_t *tx) {
    if (sector >= s_blocks || !hal::wait(SDMMC1->STA, SDMMC_STA_DPSMACT, 0, 100))
        return false;
    SDMMC1->ICR = k_data_flags;
    SDMMC1->DTIMER = k_block_clocks;
    SDMMC1->DLEN = 512;
    SDMMC1->DCTRL = (9u << SDMMC_DCTRL_DBLOCKSIZE_Pos) | (rx ? SDMMC_DCTRL_DTDIR : 0);
    if (!command(rx ? 17 : 24, s_block_addressed ? sector : sector * 512, Reply::Status, true))
        return false;
    const auto start = uptime_ms();
    unsigned offset = 0;
    for (;;) {
        const auto flags = SDMMC1->STA;
        if ((flags & k_data_errors) || uptime_ms() - start > k_block_ms)
            return false;
        // Service the FIFO in eight-word bursts at the half-full threshold.
        // FatFs may supply a buffer without word alignment.
        if (offset < 512 && rx && (flags & SDMMC_STA_RXFIFOHF)) {
            for (unsigned i = 0; i < 8; ++i) {
                const uint32_t word = SDMMC1->FIFO;
                std::memcpy(rx + offset, &word, 4);
                offset += 4;
            }
        } else if (offset < 512 && tx && (flags & SDMMC_STA_TXFIFOHE)) {
            for (unsigned i = 0; i < 8; ++i) {
                uint32_t word;
                std::memcpy(&word, tx + offset, 4);
                SDMMC1->FIFO = word;
                offset += 4;
            }
        } else if (flags & SDMMC_STA_DATAEND) {
            while (rx && offset < 512 && !(SDMMC1->STA & SDMMC_STA_RXFIFOE)) {
                const uint32_t word = SDMMC1->FIFO;
                std::memcpy(rx + offset, &word, 4);
                offset += 4;
            }
            break;
        }
    }
    SDMMC1->ICR = k_data_flags;
    return offset == 512 && sdmmc_ready();
}
} // namespace

uint32_t sdmmc_init() {
    s_blocks = 0;
    if (!initialise())
        s_blocks = 0;
    return s_blocks;
}

bool sdmmc_ready() {
    const auto start = uptime_ms();
    do {
        if (!(SDMMC1->STA & SDMMC_STA_BUSYD0)) {
            if (!command(13, s_rca))
                return false;
            const auto status = SDMMC1->RESP1;
            if ((status & 0x1f00u) == 0x0900u) // ready for data, TRAN state
                return true;
        }
    } while (uptime_ms() - start < 1000);
    return false;
}

bool sdmmc_read(uint32_t sector, uint8_t *data) {
    return block(sector, data, nullptr);
}
bool sdmmc_write(uint32_t sector, const uint8_t *data) {
    return block(sector, nullptr, data);
}

bool sdmmc_recover() {
    if (!s_blocks)
        return false;
    reset_controller(k_clkcr_data);
    // The first status can still carry the failed transfer's error bits, which
    // reading clears. A swapped card doesn't answer to the old address.
    return sdmmc_ready() || sdmmc_ready();
}
