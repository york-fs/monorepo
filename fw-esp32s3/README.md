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

## Dashboard checks

From `fw-esp32s3/` after installing the web dependencies, run:

    npm --prefix web test
    cc -std=c11 -Wall -Wextra -Werror -Imain -I../shared/charger-monitor \
        test/history.c main/history_sample.c ../shared/charger-monitor/cm_model.c \
        ../shared/charger-monitor/cm_derived.c ../shared/charger-monitor/cm_wire.c -o /tmp/cm-history-test
    /tmp/cm-history-test

The C test checks the STM32 snapshot encoder against the ESP32 decoder.
The U5G9 host test Logger.Session covers single and paired file reads.
The Vue tests check rendered markup and the data passed to charts, with
the browser-only canvas adapter replaced during server rendering.

The Live summary covers the loaded portion of the latest recording or
unrecorded interval. Load up to 24 h to include earlier samples. Heatmaps
use relative fresh extrema. Δ mV uses the mean of present fresh cell
readings. Individual histories retain up to two hours in ESP32 memory.
Corner arrows identify the fresh minimum and maximum shown in the matrix header.
For ties, only the first matching channel is marked. A flat matrix has no arrows.

Live graphs use light shading for reported charge phases and a stronger band
between the high and low cell readings. Gaps separate missing data and session
changes. Fault markers default to on. Optional balance ticks appear on the
timeline for the selected window, with individual changes in the event list.
Live graph CSV exports contain only samples in the displayed window.
A session comparison accepts another cm-log v1 CSV with the same pack map,
aligned by elapsed time, and keeps the original session's events and summary.
