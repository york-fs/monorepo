# YorkFS ESP32-S3 charger monitor bridge

ESP-IDF v6.1 firmware for the ESP32-S3 N16R8 beside the U5G9 charger
monitor. It mirrors the 921600-baud STM32 link (UART0, GPIO43/44) to the
native USB port, runs the `yfscharger` hotspot and serves the web app at
http://192.168.4.1: live data over a WebSocket, a rolling 24 h history in
PSRAM, and session downloads through the STM32 file protocol. The STM32 stays
the only SD card reader and writer.

The data formats are in [docs/charger-monitor](../docs/charger-monitor/). The
model, wire format and file protocol are shared with the STM32 in
[shared/charger-monitor](../shared/charger-monitor/).

## Build

The web app (`web/`, Vue 3, Vite, TypeScript, Chart.js) is gzipped into
flash, so build it first:

    npm --prefix web ci
    npm --prefix web run build
    python3 embed_web.py
    idf.py build
    idf.py -p PORT flash

`npm --prefix web run dev` serves the app on the PC with mock data. See
[flashing](../docs/charger-monitor/flashing.md) for ports, a blank chip and
the checks after flashing.
