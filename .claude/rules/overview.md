# Project overview

Monorepo for the York Formula Student (YFS) electric vehicle electronics: STM32 firmware, a telemetry dashboard,
documentation, and KiCad board projects. The car competes in FSUK, full EV class, 2026 rules. The team is small but
growing.

## Layout

- `fw-f103/` - STM32F103 firmware. Self-contained CMake project (presets, build dirs, toolchain file).
- `fw-u5g9/` - STM32U5G9 platform and the charger monitor, the same kind of CMake project. See `fw-u5g9.md`.
- `fw-esp32s3/` - ESP-IDF firmware and Vue web app for the charger monitor's ESP32-S3. See `fw-esp32s3.md`.
- `shared/charger-monitor/` - C model, wire format and file protocol built into both monitor MCUs.
  - `src/` - firmware, one directory per board plus shared code (see below).
  - `system/` - CMSIS headers, startup code and linker script for the STM32F103C8.
  - `test/` - GTest unit tests for platform-independent code, built with the `host` preset.
- `dashboard/` - telemetry dashboard (FastAPI backend, Vue frontend). See `dashboard.md`.
- `kicad/` - one submodule per PCB. Separate repositories, pinned to match firmware versions.
- `manual/` - Typst electronics manual. `docs/` - datasheets, CAN specs (`docs/can/inverter.dbc`), flowcharts.
- `freertos/` - FreeRTOS kernel submodule, kept at the root to be shared by future firmware for other MCUs.
- `scripts/` - one-off Python helpers (BOM merging, resistor selection, charge log viewing).

## Boards and executables

Every car board uses an STM32F103C8 (Cortex-M3) running FreeRTOS. Each `fw-f103` executable matches a board:

| Executable    | Source (in `fw-f103/`) | Role |
|---------------|------------------------|------|
| `bms-master`  | `src/bms/`             | Accumulator BMS master. Polls segments over I2C, senses pack current, owns the BMS shutdown output, drives the Elcon charger over CAN, stores config in EEPROM. |
| `bms-segment` | `src/bms/`             | One per accumulator segment. MAX14921 AFE for cell voltages, muxed thermistors, passive balancing. I2C slave to the master; no CAN. |
| `precharge`   | `src/precharge/`       | Precharge/AIR control state machine (`LedCheck`, `Precheck`, `Standby`, `Precharge`, `PrechargeHold`, `Active`). Also has a charge mode. |
| `front`       | `src/front/`           | Front distribution. APPS (throttle map, calibration), dashboard TS/RTD buttons and LEDs, RTD horn, front shutdown samples, front LVS fuse sampling. |
| `rear`        | `src/rear/`            | Rear distribution and overall car logic. Decides TS/RTD activation, commands the inverter, samples rear shutdown/fuses via an I2C GPIO expander, sends radio telemetry. |
| `charger`     | `src/charger/`         | `kicad/charge-tester` bench board, not on the car. CC/CV setpoints commanded over CAN. |

The charger cart also carries the charger monitor: an STM32U5G9 with an 800x480 LCD and SD logging (`fw-u5g9`,
executable `charger-monitor`) and an ESP32-S3 serving a web app over Wi-Fi (`fw-esp32s3`). It only listens to the cart
bus and is not part of charge control.

## Car-level behaviour

- Inverter is a DTI (HV-550), controlled by the rear over CAN (`fw-f103/src/dti.hh`).
- Front sends `ts_activation_desired`/`rtd_activation_desired` from the dashboard buttons in its status message.
- Rear computes `TsPreventionFlags` and `RtdPreventionFlags` (`fw-f103/src/rear/shutdown.hh`) from shutdown state,
  fuses, node liveness, precharge state, inverter faults and BMS flags. With no TS prevention flags it sends the
  precharge a heartbeat and allows inverter DC current; otherwise it zeroes inverter current.
- Precharge opens the AIRs if the rear heartbeat is missing for 250 ms.
- BMS opens the shutdown circuit 200 ms after a (controlled) fault.
- RTD latches once TS is active, APPS are calibrated, RTD is requested and the brake is pressed.

## Timing interdependencies

Several constants across boards are tuned relative to each other. Check the doc comments before changing any:

- rear `k_prevention_grace_period` (50 ms) < BMS `k_shutdown_assert_delay` (200 ms) < precharge
  `k_heartbeat_timeout` (250 ms). The rear cuts inverter power before the AIRs open.
- front `k_activation_grace_period` (500 ms) < precharge `k_rate_limit_time` (3000 ms).
- front `k_button_lockout_duration` > activation grace period and hold duration.
- `config::k_status_period` and `config::can_timeout()` set status message rates and `TimeTracked` expiry.

## Testing

Hardware changes are bench tested board by board, then tested on the whole car. Claude can't run either, so after a
firmware change, say what should be checked on the bench or car.

Hardware revisions are tracked loosely; some KiCad submodules are tagged.
