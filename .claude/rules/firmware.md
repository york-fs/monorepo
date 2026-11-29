---
paths:
  - "fw-f103/src/**"
  - "fw-f103/system/**"
  - "fw-f103/test/**"
  - "fw-f103/CMakeLists.txt"
  - "fw-f103/CMakePresets.json"
---

# Firmware

## Build

- CMake project root is `fw-f103/`. FreeRTOS comes from the root `freertos/` submodule.
- Presets: `release` (LTO), `debug`, `host` (unit tests). Build dirs are `fw-f103/build-<preset>`.
- CI configures with `-DCMAKE_COMPILE_WARNING_AS_ERROR=ON`, so new warnings fail the build.
- CI runs clang-format on all `*.cc`/`*.hh`. Format changed files with `clang-format -i`.
- `add_stm_executable` in `fw-f103/CMakeLists.txt` defines each board, with its own `FreeRTOSConfig.h`
  (`*_freertos_config.h`).
- Platform-independent code (CAN message encode/decode, APPS maths, charging algorithm, DTI) goes in the `shared`
  object library so it can be unit tested on the host. Hardware-dependent code must not be added there.
- `flash-<target>` and `trace-<target>` targets exist if stlink is installed. Don't run them; let the user flash.

## Code conventions

- C++20, 4-space indent, 120 columns, `.cc`/`.hh` extensions. C only for `miniprintf.c`.
- Constants are `k_snake_case`, file-local statics are `s_snake_case`, members `m_snake_case`. File-local code sits
  in an anonymous namespace.
- No heap. FreeRTOS objects are statically allocated through the wrappers in `fw-f103/src/freertos.hh` (`Task<N>`,
  `Queue<T, N>`, `Mutex`, `PeriodScheduler`). Objects are global statics initialised in `app_main()`.
- Direct register access via CMSIS (`stm32f103xb.h`). HAL helpers are in `fw-f103/src/hal.hh` and
  `fw-f103/src/hal/{gpio,can}.hh`; there is no vendor HAL.
- Interrupt handlers are `extern "C"` functions overriding the startup vector names. Use `*_isr` FreeRTOS variants
  with a `freertos::InterruptYielder` in ISRs.
- IRQs that call FreeRTOS must have priority >= 5 (`configMAX_SYSCALL_INTERRUPT_PRIORITY`).
- Use `util::FlagBitset<Enum>` for error/status flag sets.
- `TimeTracked<T>` stores received CAN data that goes stale; `receive_isr()` from the CAN callback, `get()` in tasks.
- Debug output goes over SWO via `hal::swd_printf`, in an `swd` task only started when `config::enable_debug_logs()`
  (i.e. non-NDEBUG builds).
- System clock is 56 MHz from an 8 MHz crystal (APB1 28 MHz), set up in `main()` in `fw-f103/src/hal.cc`, which then
  calls `app_main()`. `bms-segment` runs from the 8 MHz HSI in low power mode.

## Safety

This firmware controls the tractive system and shutdown circuit. Be conservative: don't relax fault checks, timeouts
or thresholds unless asked, and point out any safety implications of a change.
