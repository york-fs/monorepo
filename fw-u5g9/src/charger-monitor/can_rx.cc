#include "can_rx.hh"
#include "hal/fdcan.hh"

namespace {
constexpr unsigned k_size = 512;
cm_frame_t s_frames[k_size];
volatile unsigned s_head, s_tail, s_received, s_dropped, s_lost;
} // namespace

bool can_rx_start() {
    return hal::fdcan::start_monitor();
}

extern "C" void FDCAN1_IT0_IRQHandler() {
    const auto flags = FDCAN1->IR & (FDCAN_IR_RF0N | FDCAN_IR_RF0L);
    FDCAN1->IR = flags;
    if (flags & FDCAN_IR_RF0L)
        s_lost = s_lost + 1;
    hal::fdcan::Frame frame;
    while (hal::fdcan::receive(frame)) {
        s_received = s_received + 1;
        const unsigned head = s_head;
        const unsigned next = (head + 1) % k_size;
        if (next == s_tail) {
            s_dropped = s_dropped + 1;
            continue;
        }
        auto &out = s_frames[head];
        out.id = frame.id;
        out.ext = frame.extended;
        out.dlc = frame.length;
        __builtin_memcpy(out.data, frame.data, sizeof frame.data);
        out.t_ms = uptime_ms();
        __DMB();
        s_head = next;
    }
}

bool can_rx_pop(cm_frame_t *out) {
    const unsigned tail = s_tail;
    if (tail == s_head)
        return false;
    __DMB();
    *out = s_frames[tail];
    __DMB();
    s_tail = (tail + 1) % k_size;
    return true;
}

void can_rx_stats(can_rx_stats_t *out) {
    *out = {s_received, s_dropped, s_lost, hal::fdcan::k_bitrate, hal::fdcan::running()};
}

void can_rx_bus_state(uint32_t *rec, uint32_t *lec, bool *passive, bool *off) {
    static uint32_t s_lec;
    const auto status = FDCAN1->PSR;
    if ((status & FDCAN_PSR_LEC) != FDCAN_PSR_LEC) // all ones: no change since the last read
        s_lec = status & FDCAN_PSR_LEC;
    *rec = (FDCAN1->ECR & FDCAN_ECR_REC) >> FDCAN_ECR_REC_Pos;
    *lec = s_lec;
    *passive = status & FDCAN_PSR_EP;
    *off = status & FDCAN_PSR_BO;
}
