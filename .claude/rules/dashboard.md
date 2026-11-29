---
paths:
  - "dashboard/**"
  - "src/rear/**"
---

# Telemetry dashboard

- The rear board's `radio_task` sends a telemetry frame every 100 ms over UART (115200 baud) to a radio. A frame is
  big-endian fields, an STM32 CRC32, COBS encoding and a zero delimiter.
- `dashboard/main.py` (FastAPI, managed with uv) reads frames from the receiving radio on `/dev/ttyUSB0`, parses them
  with a `struct` format string, and streams them to the frontend over SSE. `events.py` logs fault events.
- `dashboard/frontend/` is Vue 3 + TypeScript + Chart.js, built with Vite. Use pnpm (`type-check`, `lint`, `format`,
  `build`).
- The frame layout and flag/enum definitions are duplicated in `fw-f103/src/rear/rear.cc` (`RadioData`, `radio_task`),
  `dashboard/main.py` and `dashboard/frontend/src/`. Keep them in sync; enum order must match the firmware.
