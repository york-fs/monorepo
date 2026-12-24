# Flashing the charger monitor

The monitor has two MCUs, flashed separately: the STM32U5G9 (`fw-u5g9`) over
SWD and the ESP32-S3 (`fw-esp32s3`) over its native USB port. Either can be
updated alone, provided both still speak the same link protocol
(`link-protocol.md`).

## Tools

- STM32: STM32CubeCLT 1.22 (Arm GNU toolchain, CMake, Ninja and
  STM32CubeProgrammer), or those tools installed separately. An ST-Link on
  the board's SWD header.
- ESP32: ESP-IDF v6.1 and Node 24. Load the IDF environment first
  (`. $IDF_PATH/export.sh`, or the activation script from the ESP-IDF
  installation manager).

## STM32U5G9

Release is the default build. From `fw-u5g9/`:

    cmake --preset release
    cmake --build --preset release
    python3 check_image.py build-release
    cmake --build build-release --target flash-charger-monitor

The flash target runs
`STM32_Programmer_CLI -c port=SWD mode=UR -d build-release/charger-monitor.elf -v -hardRst`,
so it connects under reset, programs, verifies and restarts. CI also keeps
`charger-monitor.bin` as the `release-fw-u5g9` artifact; flash it at
`0x08000000` if not building locally.

- Programming the ELF writes only the image. The settings record in the
  last 8 KiB of flash (raw CAN capture on/off) survives. A full chip erase
  resets it to the defaults.
- The board runs with TrustZone disabled, the factory default. Leave the
  option bytes alone.
- Keep the previous ELF to roll back.
- Resetting or flashing the STM32 also restarts the ESP32, so the ESP32's
  USB port drops for a few seconds and may come back under a new name.

Check: after the reset the panel plays the boot animation and shows
Overview. The ESP32 USB port prints
`# charger monitor <version> boot, ..., reset: reset pin` and, about 5 s
later, a `# boot: done after ...` line
(`scripts/charger-monitor/monitor.py --port PORT`).

## ESP32-S3

From `fw-esp32s3/`, with `PORT` the board's USB port (`COMn` on Windows,
`/dev/cu.usbmodem*` on macOS, `/dev/ttyACM*` on Linux):

    npm --prefix web ci
    npm --prefix web run build
    python3 embed_web.py
    idf.py build
    idf.py -p PORT flash

`idf.py flash` writes the bootloader, the partition table and the app. CI
keeps them as the `release-fw-esp32s3` artifact.

- `sdkconfig` is generated once from `sdkconfig.defaults`. Delete it after
  the defaults change, or the new settings are not used.
- If the port does not appear (a blank chip, or firmware that crashes before
  USB starts), hold BOOT while pressing RESET, release BOOT, and flash again.
  Press RESET afterwards.
- `idf.py -p PORT monitor` shows the ESP32 log and the mirrored STM32 lines.
  Opening the port from other tools can reset the chip; the scripts in
  `scripts/charger-monitor/` avoid that.

Check: the `yfscharger` hotspot appears (password `formulastudent`) and
http://192.168.4.1 shows the live page. Connecting a browser also sets the
STM32's clock.

## A new board

1. Flash the STM32, then the ESP32.
2. Insert a FAT32 or exFAT card. Settings > Storage shows its state, and
   Format card prepares a new card.
3. Join the hotspot from a phone or laptop to set the clock. Without a coin
   cell the clock is lost at power-off, and session files record whether it
   was valid.
4. Run the regression checks in `bench.md` with replay before using the
   board on the cart.
