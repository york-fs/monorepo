---
paths:
  - "fw-esp32s3/**"
---

# fw-esp32s3

- ESP-IDF v6.1 project for the ESP32-S3 N16R8 (16 MB flash, octal PSRAM). C, not C++.
- The web app in `web/` (Vue 3, Vite, TypeScript, Chart.js) is built, then gzipped into `main/web_assets.c` by
  `embed_web.py` (generated, not committed), then the firmware is built. `npm --prefix web run dev` uses mock data.
- UART0 (GPIO43/44) is the 921600-baud STM32 link; the console is on the native USB port, which also mirrors the link.
  The USB port's DTR/RTS lines reset the chip: open it as `scripts/charger-monitor/bench_serial.py` does.
- The STM32 is the only SD card reader and writer. Downloads go through the Q1 file protocol, one request in flight,
  and must never stall the live feed.
- Protocol and snapshot formats are in `docs/charger-monitor/link-protocol.md`; keep `web/src/telemetry/` in step
  with `shared/charger-monitor/`.
