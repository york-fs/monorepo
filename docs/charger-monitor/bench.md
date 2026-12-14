# Charger monitor bench procedure

Standalone bench: the U5G9 board with its panel, an ST-Link, the ESP32-S3 on
USB and an expendable FAT32 card. Replay never touches the CAN bus.

## Setup

- Tools: STM32CubeCLT (or the Arm GNU toolchain and STM32CubeProgrammer),
  ESP-IDF v6.1, Node 24, Python 3 with `pyserial`.
- The ESP32 USB port is `COMn` on Windows and `/dev/cu.usbmodem*` on macOS.
  Its name can change when the USB hub re-enumerates.
- All scripts open the port through `bench_serial.py`, which avoids the
  DTR/RTS sequence that reboots the ESP32-S3.
- On macOS, keep live captures out of cloud-synced folders: a slow write
  there can stall the capture.

## Flash

    cmake --preset release && cmake --build --preset release      # in fw-u5g9/
    STM32_Programmer_CLI -c port=SWD mode=UR -d build-release/charger-monitor.elf -v -hardRst

    npm --prefix web ci && npm --prefix web run build             # in fw-esp32s3/
    python3 embed_web.py && idf.py build flash

Do not reset during an open recording unless that is the test.

## Regression run

From the repository root, with `P` the ESP32 port:

    python3 scripts/charger-monitor/monitor.py --port $P --seconds 15 --save boot.txt
    python3 scripts/charger-monitor/replay_sim.py --port $P --seconds 23 --fault C --drop-seg D \
        --keys "1:LP 4:MARK 14:L+ 16:RP 18:BACK 19:LP" --set-time --show
    python3 scripts/charger-monitor/replay_sim.py --port $P --seconds 15 --charge CC \
        --keys "4:MARK 7:L+ 10:LP" --show
    python3 scripts/charger-monitor/cm_files.py --port $P get --all --out files/

Check:
- the `# boot:` report after an external reset, `lcdstall=0`;
- every page on the panel, without tearing;
- all `# replay:` UART counters at 0 after the port opens (opening the port
  can add a damaged line);
- the first run shows CV, segment C overtemperature, D missing and Mark 1;
  the second clears C, restores D, shows CC and adds Mark 2;
- the open session answers `E1,BUSY`; older sessions download with
  matching hashes;
- five minutes after the last BMS status the session closes with
  `bms_silent_5min`, both Marks and 0 dropped records.

## Recovery and soak

On an expendable card: cold boot without a card, insertion, removal and
reinsertion during recording and while idle, power cuts, an ESP32 reset,
low space and a full card. Earlier closed files must keep their hashes
(`cm_files.py get --all` and compare the manifests), except those pruned on
purpose.

For a soak, record with `replay_sim.py --seconds 0 --save soak.txt` and
summarise with `soak_summary.py soak.txt`. `lcdstall` must stay 0. Avoid
SWD access during a soak: halts inflate the measured gaps.

## Static checks

`python3 fw-u5g9/check_image.py fw-u5g9/build-release` checks the passive
CAN configuration, the LTDC timing, the vector table, memory regions and
forbidden dependencies. CI runs it on every release build.
