#include "fdcan.hh"

namespace {
constexpr uint32_t k_passive = FDCAN_CCCR_MON | FDCAN_CCCR_DAR;
}

bool hal::fdcan::running() {
    constexpr uint32_t k_stopped = FDCAN_CCCR_INIT | FDCAN_CCCR_CSA | FDCAN_CCCR_ASM;
    return (FDCAN1->CCCR & (k_passive | k_stopped)) == k_passive;
}

bool hal::fdcan::start_monitor() {
    enable(RCC->APB1ENR2, RCC_APB1ENR2_FDCAN1EN);
    clear(FDCAN1->CCCR, FDCAN_CCCR_CSR);
    if (!wait(FDCAN1->CCCR, FDCAN_CCCR_CSA, 0, 10))
        return false;
    set(FDCAN1->CCCR, FDCAN_CCCR_INIT);
    if (!wait(FDCAN1->CCCR, FDCAN_CCCR_INIT, FDCAN_CCCR_INIT, 10))
        return false;
    set(FDCAN1->CCCR, FDCAN_CCCR_CCE);
    FDCAN1->CCCR = FDCAN_CCCR_INIT | FDCAN_CCCR_CCE | k_passive;
    if ((FDCAN1->CCCR & k_passive) != k_passive)
        return false;
    FDCAN1->NBTP = (19u << FDCAN_NBTP_NBRP_Pos) | (11u << FDCAN_NBTP_NTSEG1_Pos) | (2u << FDCAN_NBTP_NTSEG2_Pos) |
                   (2u << FDCAN_NBTP_NSJW_Pos);
    // No filters. All data frames go to FIFO0, including unknown IDs.
    FDCAN1->RXGFC = FDCAN_RXGFC_RRFE | FDCAN_RXGFC_RRFS;
    FDCAN1->IE = FDCAN_IE_RF0NE | FDCAN_IE_RF0LE;
    FDCAN1->ILE = FDCAN_ILE_EINT0;
    irq_enable(FDCAN1_IT0_IRQn, 5);
    clear(FDCAN1->CCCR, FDCAN_CCCR_INIT);
    return wait(FDCAN1->CCCR, FDCAN_CCCR_INIT | k_passive, k_passive, 10);
}

bool hal::fdcan::receive(Frame &frame) {
    const uint32_t status = FDCAN1->RXF0S;
    if (!(status & FDCAN_RXF0S_F0FL))
        return false;
    const unsigned index = (status & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos;
    // U5 fixed RAM layout in words: 28 standard filters, 8 extended
    // filters, then three FIFO0 elements of 2 header and 16 payload words.
    auto ram = reinterpret_cast<volatile const uint32_t *>(SRAMCAN_BASE) + 28 + 8 * 2 + index * 18;
    frame = decode(ram);
    __DMB();
    FDCAN1->RXF0A = index;
    return true;
}
