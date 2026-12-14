# YorkFS STM32U5G9

The charger monitor runs a cooperative main loop. The board entry point is
[`app_main()`](src/charger-monitor/board.cc). [`app_poll()`](src/charger-monitor/app.cc)
owns the model, FatFs, LVGL and the protocol. The USART1 and FDCAN1
interrupts exchange data through bounded rings. A dashboard can provide its
own `app_main()`, board functions and IRQ handlers and link FreeRTOS there.
There is no dashboard executable yet. Behaviour, data formats, flashing and
the bench procedure are in [docs/charger-monitor](../docs/charger-monitor/).

## Build and test

From this directory, use CMake 3.25 or newer, Ninja and the Arm GNU embedded
toolchain. Installations via STM32CubeCLT work. The STM32 build uses no
CubeMX project, ST HAL, ST LL drivers or RTOS.

```sh
cmake --preset debug
cmake --build --preset debug
cmake --preset release
cmake --build --preset release
```

Each output directory contains `charger-monitor.elf`, `charger-monitor.map`
and `charger-monitor.bin`. Release uses size optimisation and LTO. Windows
serialises the LTO link to avoid a temporary-file race with GNU Make.

To flash over SWD with STM32CubeProgrammer on the `PATH`, build the
`flash-charger-monitor` target, e.g.
`cmake --build build-release --target flash-charger-monitor`. See
[flashing](../docs/charger-monitor/flashing.md).

With a native C/C++20 compiler and GoogleTest (`libgtest-dev` on Ubuntu,
`googletest` in Homebrew), run the host tests. Each test file is its own
executable, because each links its own fakes of the board functions. CTest
runs every test in a separate process.

```sh
cmake --preset host
cmake --build --preset host
ctest --test-dir build-host --output-on-failure
```

CI configures with `-DCMAKE_COMPILE_WARNING_AS_ERROR=ON`, as for `fw-f103`.

The host tests run the real product code against fakes of the hardware:

- **telemetry and drivers:** classic CAN FIFO element decoding, SD CSD
  capacity fields, telemetry expiry across tick wrap, sentinels and
  CRC-protected snapshots.
- **rtc_clock:** the RTC policy against a fake calendar: validity, year
  range, corrections, leap days and the 2100 cutoff.
- **link_uart:** the ESP32 link against a fake UART: line assembly, damaged
  and over-long lines, RX overflow, the diagnostics reserve and TX draining.
- **input:** controls against fake switches and encoders: debounce, the Mark
  hold and encoder detents with wrap.
- **settings:** the settings record against a fake flash page: defaults,
  CRC, magic and version rejection, a failed save, and the byte layout.
- **watchdog:** reset-cause names and precedence against fake reset flags,
  the 8 s timeout and kicks.
- **panel_wait:** the bounded LTDC reload wait against a fake LTDC: normal
  waits, one count per stall, no repeated timeouts while stalled, recovery.
- **logger_\*:** logger, SD and file-server code on FatFs over a RAM disk:
  - session start and the 5 min close;
  - cm-log v1 structure;
  - power loss and renumbering;
  - pruning and a full card;
  - Q1 LIST paging and READ transfers;
  - a card swapped while idle: `E1,IO` and a remount, not an empty list.
Physical CAN reception and ACK behaviour require an instrumented bus test.
[PC replay](../scripts/charger-monitor/replay_sim.py) exercises the UART and application.

## Hardware record

The board uses an STM32U5G9ZJTxQ in LQFP144 with TrustZone disabled.
See [pin configuration](src/charger-monitor/board.cc) and
[clock initialisation](src/hal/clock.cc). Clock failure stage numbers are
available in the debugger as `s_clock_fault`.

| Function | Pins | Setup |
|---|---|---|
| LCD RGB, sync and clock | PE0, PE2-15, PB2, PD0-1, PD3, PD6, PD8-15 | AF8, 30 MHz LTDC, RGB565 |
| Panel enable and backlight | PB9, PC6 | GPIO, AF3 TIM8 CH1 at 20 kHz |
| Encoder counters | PA0-1, PA6-7 | AF1 TIM2 and AF2 TIM3 |
| Encoder pushes | PA2, PA8 | Input pull-ups, active low |
| Buttons | PC0-3 | External pull-ups, Back and Mark on PC0/1 |
| ESP32 link and reset | PA9-10, PH9 | AF7 USART1 921600 8N1, reset output low |
| Cart CAN | PH14 RX, PH13 TX pad | AF9 RX, TX pad kept as input with pull-up |
| SDMMC1 | PC8-12, PD2 | AF12, four data lines at 12 MHz |
| RTC | PC14-15 | LSE, backup marker in TAMP BKP0R |

- HSI16 drives PLL1 at 320 MHz. R supplies the 160 MHz core and Q supplies
  80 MHz to FDCAN. Classic bus monitoring uses 20 x 16 time quanta at
  250 kbit/s. The monitor checks MON and DAR before leaving initialisation.
- PLL3 uses 16 MHz / 2 x 30 / 8. Keep the accumulated LTDC timing in
  [ltdc.cc](src/hal/ltdc.cc) and the vertical blank swap together.
  The two aligned framebuffers occupy 1,536,000 bytes. DMA2D accelerates
  the A8 boot artwork in [display](src/display/).
- HSI48 drives SDMMC. Initialisation starts at 400 kHz. The FatFs adapter
  issues one block per command with bounded waits and hardware flow control.
  Keep the full peripheral reset on each mount attempt.
- The linker reserves the final 8 KiB at `0x083fe000` for the existing
  settings record. The main stack reservation is 16 KiB. Newlib stdio has
  a bounded 4 KiB arena. LVGL uses its own pool.
- The CMSIS headers, ST startup assembly and adapted linker script came
  from the pre-migration U5 project at `48a0a0c` (STM32CubeU5 1.9.0).
  See [CMSIS licence](system/LICENSE-CMSIS.txt) and
  [device licence](system/LICENSE-device.txt). Consult ST's
  [U5F9/G9 documentation](https://www.st.com/en/microcontrollers-microprocessors/stm32u5f9-5g9/documentation.html)
  and [ES0595](https://www.st.com/resource/en/errata_sheet/es0595-stm32u5fxxx-and-stm32u5gxxx-device-errata-stmicroelectronics.pdf)
  when changing peripherals.
