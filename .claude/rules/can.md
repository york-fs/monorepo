---
paths:
  - "fw-f103/src/**"
  - "shared/charger-monitor/**"
  - "dashboard/**"
  - "docs/can/**"
---

# CAN bus

- Bus speed is 250 kbps everywhere (`config::k_can_speed`), set by the Elcon charger's fixed rate.
- Node IDs are in `fw-f103/src/config.hh`: rear 1, front 2, BMS 3, precharge 4, DTI inverter 5, charger 6.
- Internal messages use 29-bit extended IDs: `PRIO[2:0] | SUB_ID[7:0] | PACKET_ID[9:0] | NODE_ID[7:0]`, where node ID
  is the sender. Priority 0 is highest.
- The DTI inverter and Elcon charger use their own formats (`fw-f103/src/dti.*`, `fw-f103/src/bms/elcon.*`).

## Message definitions

Each board has `can_messages.hh/.cc` defining structs with:

- `static constexpr std::uint32_t packet_id()` (10-bit) and `default_priority()`
- `static std::optional<T> decode(util::Stream &)` and `bool encode(util::Stream &) const`
- optionally `std::uint8_t sub_id()`, with `decode(stream, sub_id)`

Messages from different nodes can reuse packet IDs. Send with `hal::can::transmit(node_id, msg)`; receive with
`hal::can::listen<Msg, callback>(node_id, filter_index)`, where the callback runs in ISR context.

`node_status` messages (0x100-0x102) carry CAN stats, uptime and MCU temperature from most nodes.

Changing a message layout affects every receiver, the radio telemetry and the dashboard. Update all of them together.
- The charger monitor decodes the BMS, precharge and Elcon messages in `shared/charger-monitor/cm_model.c`. Update it
  (and its host tests) when one of those layouts changes.
