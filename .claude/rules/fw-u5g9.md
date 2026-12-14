---
paths:
  - "fw-u5g9/**"
  - "shared/charger-monitor/**"
---

# fw-u5g9

## Build and test

- CMake project root is `fw-u5g9/`, with the same `debug`, `release` (LTO) and `host` presets as `fw-f103`.
- Host tests are GoogleTest, one executable per test file because each links its own board fakes. Run them with
  `ctest --test-dir fw-u5g9/build-host`; each test runs in its own process. Add a test with each behaviour change.
- `fw-u5g9/check_image.py <build dir>` checks the passive CAN setup, the LTDC timing, the vector table, memory regions
  and forbidden dependencies. CI runs it on release builds.
- Flash with `STM32_Programmer_CLI -c port=SWD mode=UR -d build-release/charger-monitor.elf -v -hardRst`, but let the
  user flash.

## Structure

- `src/hal/`, `src/display/`, `src/input/` are the reusable U5 platform: CMSIS-only C++20 drivers, the LCD/LVGL layer
  and controls. They must not depend on `src/charger-monitor/`; the Debug `portability-check` target fails the build if
  they do.
- `src/charger-monitor/` is the monitor: board setup, the model feed, UI, SD logging, the ESP32 link and file server.
- The monitor runs a cooperative main loop (`app_poll()`); only the future dashboard is meant to link FreeRTOS. Keep
  work per pass bounded: the IWDG times out after 8 s.
- FatFs and LVGL v9.2.2 are vendored unmodified in `third_party/`. LVGL, FatFs and the boot artwork stay C.

## Invariants

- Passive CAN only: FDCAN1 in bus monitoring with automatic retransmission off (MON | DAR), PH13 (TX pad) an input,
  no TX buffer use. Never add CAN transmit, ACK or charger control.
- The LTDC timing in `src/hal/ltdc.cc` was validated on the panel. Do not change it or the vertical-blank swap.
- Preserve the cm-log v1 session format and the link protocol (`docs/charger-monitor/`). Bump the version for an
  incompatible change.
- The last 8 KiB of flash hold the settings record.

## Testing

Bench checks need the board, panel, ESP32 and a card (`docs/charger-monitor/bench.md`). Claude can't run them unless
the user has the bench attached, so after a change say what should be checked.
