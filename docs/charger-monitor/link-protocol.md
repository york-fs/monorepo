# STM32 <-> ESP32 <-> browser protocol

## UART link
USART1 (STM32 PA9/PA10) <-> ESP32-S3 UART0 (GPIO44 RX / GPIO43 TX), 921600 8N1, no flow control.
Text lines ending in `\n`. The ESP32 also mirrors everything to its USB serial port
and forwards anything the PC types to the STM32.

### STM32 -> ESP32
| Line | Rate | Meaning |
|---|---|---|
| `J1,<crc32 hex8>,<json>` | 2 Hz | Live snapshot, format v1 (below). The ESP32 drops it if the CRC is wrong. |
| `# ...` | 1 Hz | Human-readable diagnostics (CAN, decode, link, segments, precharge). |
| `F,<t_ms>,<id hex>,<E\|S>,<dlc>,<hex>` | per frame | Raw real CAN frame (bench capture; `g_dump_raw`). |

### ESP32 or PC -> STM32
| Line | Meaning |
|---|---|
| `T,<unix ms>` | Set the RTC (sent by a browser when it connects; applied if the clock isn't set or is more than 2 s out). |
| `R,<id hex>,<E\|S>,<dlc>,<hex>` | Replay frame from the PC simulator. Applied to the model, never sent on CAN. Shown as REPLAY. |
| `K,<key>` | Bench controls: `L+ L- LP R+ R- RP BACK MARK`. |

Bytes with UART errors are dropped along with the rest of their line.

### Session files (v1, `fw-u5g9/src/charger-monitor/file_server.cc` <-> `fw-esp32s3/main/files.c`)
The ESP32 asks and the STM32 answers. One request is in flight at a time, with a 1 s timeout and up to 3 tries.
The STM32 stays the only SD reader/writer.
| Request (ESP32 -> STM32) | Reply (STM32 -> ESP32) |
|---|---|
| `Q1,LIST,<start>` | Up to 32 files from index `<start>`: `L1,<name>,<size>,<YYYY-MM-DDTHH:MM>,<open 0\|1>` per file, then `L1,MORE,<next start>` or `L1,END,<total>`. Empty (0-byte) files are left out unless open. |
| `Q1,LIST` | Older form, still answered: every file in one reply, then `L1,END,<count>`. The ESP32 falls back to it when `Q1,LIST,0` gets `E1,BADREQ` (an STM32 from before 0.5.1). |
| `Q1,READ,<name>,<offset>[,<max>]` | `D1,<name>,<offset>,<len>,<crc32 hex8>,<base64>` (up to `<max>` bytes, at most 3072; 768 if `<max>` is left out; len 0 = end of file). The ESP32 asks for 3072 (`shared/charger-monitor/cm_file_protocol.h`). |
| any failure | `E1,<code>,<detail>` with code `NOCARD`, `BUSY` (still recording), `NOFILE`, `BADREQ` or `IO` |

- **Names:** only `S####.CSV` and `S####.CAN` in `CMLOG/` are accepted.
- **Open session:** the file being recorded can't be downloaded until it closes. The plan defers live downloads of an open log.
- **Checks:** the ESP32 checks the offset, length and CRC of every chunk before passing it on.

## Snapshot JSON (v1)
Defined in `shared/charger-monitor/cm_wire.h` and decoded in `fw-esp32s3/web/src/telemetry/wire.ts`.
Quality codes: 0 missing, 1 stale, 2 fresh. Age: ms, or -1 if never received. Absent value: `null`.
```
{"v":1,"t":<uptime ms>,"src":"can"|"replay",
 "can":[bitrate,receiving,error_passive,bus_off],
 "rec":[state,session,rtc_valid],         state: 0 no card,1 card error,2 waiting,3 recording,4 formatting,5 card full
 "st":[q,age,flags,i2c_errors], "cur":[q,age,hv_pos_ma,hv_neg_ma],
 "sum":[q,age,min_mv,max_mv,min_c,max_c], "chg":[q,age,state],
 "pre":[q,age,precharge_v,tractive_v,flags,relays,state],
 "elc":[q,age,out_dv,out_da,flags],      Elcon charger (0.5.0 on; optional for readers)
 "seg":[ A..F: [q,age,flags,degraded,balance,[q,age x4],[q,age x3],[16 mV],[24 C]] ]}
```
About 1.7 KB, CRC-32 (zlib/IEEE) over the JSON text.

## ESP32 web server (hotspot `yfscharger`, password `formulastudent`)
| Path | |
|---|---|
| `/` and app routes | The web app, gzipped in flash (`fw-esp32s3/embed_web.py` -> `fw-esp32s3/main/web_assets.c`). |
| `/ws` | WebSocket. Pushes every valid snapshot. Accepts `T,<unix ms>` from the browser. |
| `/api/info` | `{"fw","snapshots_ok","snapshots_bad","last_snapshot_age_ms","history_capacity","psram_free_bytes"}` |
| `/api/sessions` | `{"files":[{"name","size","date","open"}],"error"?}`, streamed one STM32 page at a time. With `error` the list may be partial: `nocard`, `busy` (a download held the link for 3 s), `timeout` or `error`. |
| `/api/history` | CMH1 binary pages from the ESP32 rolling buffer. See below. |
| `/api/sessions/S0001.CSV` | The file as an attachment, streamed chunk by chunk from a worker task, so the web server and live feed keep running. One download at a time. |

A slow or vanished client is dropped and never holds up the link or the STM32.
No captive portal: phones open one in a pop-up window rather than the browser.

## Rolling live graphs (CMH1)

On the N16R8, the ESP32 reserves 5,529,600 bytes of octal PSRAM. It stores
the first CRC-valid, decodable J1 in each STM32 uptime second, up to the last
86,400 seconds. Skipped seconds produce gaps. A new ESP boot, STM32 boot
banner, or backwards STM32 uptime starts a new generation. The SD session is
independent. `/api/info` reports `history_capacity` and `psram_free_bytes`.

`GET /api/history?window=600` fetches the trailing ten minutes. All query
parameters are optional unsigned decimal integers. `window=0` requests all
retained rows. `since` is an **exclusive STM32 uptime second**, `through` an
inclusive upper second. Pin `through` and the generation (`g`) from the first
page when continuing. A generation mismatch returns HTTP 409. HTTP 503 means
storage is unavailable. A worker sends at most 4,096 records per page in 4 KiB
chunks. No SD transaction is involved.

The `application/octet-stream` body is little-endian. Its 32-byte header is
eight uint32 words: magic (ASCII `CMH1`), generation, through, continuation
second (pass as the next `since`), row count, more-pages flag, record size
(64), reserved (0). Each record has this layout:

| Offset | Field |
|---|---|
| 0, 4 | uint32 generation, STM32 uptime ms |
| 8, 12 | int32 HV+ and HV- current in mA |
| 16, 18 | uint16 lowest and highest cell in mV (BMS summary) |
| 20-22 | int8 coolest cell sensor, hottest cell sensor, hottest balancer in C |
| 23-26 | uint8 quality for voltage, current, cell temperatures and balancer temperatures (0 missing, 1 stale, 2 fresh) |
| 27-29 | uint8 fresh cell sensor count (of 70), fresh balancer count (of 20), replay flag |
| 30-31 | Reserved |
| 32 | uint32 sequence starting at 1, advancing once per stored uptime second |
| 36-63 | Reserved |

Only quality 2 contributes plot points. Temperature extrema use fresh,
present channels from fitted segments A-E. The WebSocket JSON includes an
additive `hist` field containing the same 64 bytes in base64. Both 2 Hz
snapshots in a sampled second carry the same record. The STM32 UART J1 format
is unchanged. The browser merges WebSocket and HTTP by generation and second.
