#pragma once
#include "can_frame.hh"
#include "hal.hh"
namespace hal::fdcan {
constexpr uint32_t k_bitrate = 80000000 / (20 * (1 + 12 + 3));
bool start_monitor();
// Started and still passive. The controller stops itself on a message RAM fault.
bool running();
bool receive(Frame &frame);
} // namespace hal::fdcan
