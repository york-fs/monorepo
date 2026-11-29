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
* `kicad/` - KiCad PCB project submodules
* `manual/` - Typst manual for the electronics of the car

## Building the STM32 firmware

Ensure a suitable ARM toolchain is in the `PATH` and, from `fw-f103/`, run:

    cmake --preset release -GNinja
    cmake --build build-release
    
### Flashing with stlink

If [stlink](https://github.com/texane/stlink) is installed, flash targets will be available for each executable. For
example, `flash-apps`.

## Building the unit tests

From `fw-f103/`:

    cmake --preset host -GNinja
    cmake --build build-host
    ./build-host/tests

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
