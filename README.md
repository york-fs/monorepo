# YFS Electronics Monorepo

Code and documentation repository for the York Formula Student electronics team. KiCad projects are included as
submodules but remain separate repositories to allow for separate development. The submodules can then be pinned to
a specific tag which matches the firmware and documentation versions.

## Project structure

* `dashboard` - Telemetry dashboard
* `docs/` - Manuals, flowcharts, block diagrams, etc.
* `freertos/` - FreeRTOS kernel submodule
* `fw-f103/` - STM32F103-based firmware
  * `src/` - Firmware sources
  * `system/` - CMSIS and startup code for Cortex-M3
  * `test/` - Host-runnable unit tests for the platform independent code
* `fw-u5g9/` - STM32U5G9 platform (drivers, display, input) and the charger monitor
* `fw-esp32s3/` - ESP32-S3 charger monitor bridge, Wi-Fi hotspot and web app (ESP-IDF)
* `kicad/` - KiCad PCB project submodules
* `manual/` - Typst manual for the electronics of the car
* `shared/` - C code built into more than one firmware project
* `scripts/` - Helper scripts; `scripts/charger-monitor/` holds the monitor's bench tools

## Building the STM32 firmware

`fw-f103/` and `fw-u5g9/` are separate CMake projects with the same presets. Ensure a suitable ARM toolchain is in the
`PATH` and, from the project directory (e.g. `fw-f103/`), run:

    cmake --preset release -GNinja
    cmake --build build-release
    
### Flashing with stlink

If [stlink](https://github.com/texane/stlink) is installed, flash targets will be available for each executable. For
example, `flash-apps`. `fw-u5g9` has the same targets through STM32CubeProgrammer, e.g. `flash-charger-monitor`; see
[`docs/charger-monitor/flashing.md`](docs/charger-monitor/flashing.md), which also covers the ESP32-S3.

## Building the unit tests

From `fw-f103/`:

    cmake --preset host -GNinja
    cmake --build build-host
    ./build-host/tests

From `fw-u5g9/`, where each test file is a separate executable:

    cmake --preset host
    cmake --build build-host
    ctest --test-dir build-host

## Building the ESP32-S3 firmware

See [`fw-esp32s3/README.md`](fw-esp32s3/README.md). It needs ESP-IDF v6.1 and Node.

## Building in docker

    docker run --rm -u $(id -u) -v $(pwd):/src ghcr.io/york-fs/monorepo:master cmake \
     --preset release \
     -B/src/fw-f103/build-release \
     -GNinja \
     /src/fw-f103
    docker run --rm -u $(id -u) -v $(pwd):/src ghcr.io/york-fs/monorepo:master cmake --build /src/fw-f103/build-release


## Building in podman

    podman run --rm -v $(pwd):/src ghcr.io/york-fs/monorepo:master cmake \
     --preset release \
     -B/src/fw-f103/build-release \
     -GNinja \
     /src/fw-f103
    podman run --rm -v $(pwd):/src ghcr.io/york-fs/monorepo:master cmake --build /src/fw-f103/build-release
