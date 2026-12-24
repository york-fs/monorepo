# Session log format (cm-log v1)

Source of truth: `fw-u5g9/src/charger-monitor/logger.cc`. Change the version number for any
incompatible change. Readers find columns by name from `H,columns`, so adding
columns (as the charger columns were in 0.5.0) stays v1.

## Files
On the microSD card, in `CMLOG/`:
- `S0001.CSV`, `S0002.CSV`, ...: one decoded session per file.
- `S0001.CAN`, ...: optional raw CAN companion, written only when *Settings > Logging > Raw CAN capture* is on (default off).

The next session number is one more than the highest number found in `CMLOG/`.

## Session policy
- **Start:** a session starts at the first fresh BMS status frame (0x200 from node 0x03).
- **Clean close:** after 5 minutes with no fresh BMS status, with reason `bms_silent_5min`. Missing charge-state frames (0x203) alone never close a session. The next fresh BMS status starts a new session.
- **Format:** formatting the card closes the open session first, with reason `format`.
- **Power loss or a write error** (after 3 tries): the file keeps what was written but has no `C` record, which marks it incomplete. A write error also puts the card back into detection, while live display and CAN carry on.
- **Buffering:** CSV 64 KB and raw CAN 128 KB in RAM. Writes go out in chunks of up to 16 KB per main-loop pass, with `f_sync` every 5 s. A record that doesn't fit in the buffer is dropped and counted (`E,DROPPED`, and the close record).

## CSV records
Every line starts with a record type. Fields are comma separated, and nothing is quoted. Flag-name lists use `;` between names.

### `H` header (first lines of every file)
| Key | Value |
|---|---|
| `schema` | `cm-log,1` |
| `firmware` | firmware version (`fw-u5g9/src/charger-monitor/version.hh`) |
| `session` | session number |
| `pack_map` | `yfs27-pack-AE-v0` (`shared/charger-monitor/cm_pack.h`) |
| `fitted_segments` | `5` (A-E) |
| `rtc_valid` | `1` if the RTC had been set from a browser since power-up, else `0` |
| `start_utc` | ISO-8601 UTC start time, blank if `rtc_valid` is 0 |
| `start_uptime_ms` | monitor uptime at session start |
| `source` | `can` (real bus) or `replay` (PC simulator, never on the bus) |
| `raw_can_file` | `1` if a `.CAN` companion was opened |
| `quality_codes` | `0=missing,1=stale,2=fresh` |
| `cell_busbar` | cell -> busbar map, e.g. `C0=A1,...,C13=B1` |
| `thermistors` | `ch0-3=balancer,ch4-10=A-T1..A-T7 (provisional),ch11-17=B-T1..B-T7 (provisional)` |
| `current_sign` | `unconfirmed` |
| `columns` | names of every `S` column, in order |

### `S` snapshot row (once per second)
`S,t_ms,` then:
- **BMS status:** `bms_q,bms_flags,i2c_errors`
- **Current:** `cur_q,hv_pos_ma,hv_neg_ma` (two sensors, signed mA, sign unconfirmed)
- **Summary:** `sum_q,min_cell_mv,max_cell_mv,min_temp_c,max_temp_c` (BMS summary 0x202)
- **Charge state:** `chg_q,chg_state` (0 CC, 1 CV, 2 Complete)
- **Precharge:** `pre_q,pre_state,pre_relays,pre_flags,ts_v,pc_v`. Relay bits: 1 Precharge, 2 AIR+, 3 AIR-. Bit 0 in both fields is retained in raw logs and ignored by the cart displays. States: 0 LED check, 1 Precheck, 2 Standby, 3 Precharge, 4 Precharge hold, 5 Active.
- **Elcon charger** (firmware 0.5.0 on; older files don't have these columns): `elc_q,elc_flags,elc_out_mv,elc_out_ma`. The charger's reported output, at its 0.1 V / 0.1 A resolution. Status bits: 0 Hardware failure, 1 Overtemperature, 2 Input voltage fault, 3 Battery not detected, 4 Communication timeout. Bits 0-2 are faults; 3-4 are normal while not charging.
- **Then for each fitted segment X = A...E:**
  - `X_q,X_flags,X_balance,X_degraded`
  - `X_vq`: four digits, the quality of voltage groups C0-3, C4-7, C8-11, C12-15
  - `X_c0_mv ... X_c13_mv`
  - `X_tq`: three digits, the quality of thermistor groups ch0-7, ch8-15, ch16-23
  - `X_ch0_c ... X_ch17_c`

Rules:
- **Blank:** absent (BMS sentinel, or never received).
- **Stale values:** a value under a stale quality code is the last value received. A reader must treat it as a gap, never as a current reading.
- **Quality codes:** each one applies to its own CAN group. One fresh group says nothing about another.

### `E` event row (when something changes)
`E,t_ms,TYPE,...`:
| Type | Fields |
|---|---|
| `QUALITY` | group (`bms_status`, `bms_current`, `bms_summary`, `charge_state`, `precharge`, `charger`, `seg_A`...`seg_E`), new quality name |
| `CHARGER` | `flags=0xHH`, flag names (Elcon status changed) |
| `BMS_FLAGS` | `0xHHHH`, flag names |
| `SEG_FLAGS` | segment letter, `0xHHHH`, flag names |
| `BALANCE` | segment letter, balance bitset `0xHHHH` |
| `CHARGE_STATE` | `CC` / `CV` / `Complete` |
| `PRECHARGE` | state name, `relays=0xH`, `flags=0xHHHH`, flag names |
| `SOURCE` | `can` / `replay` |
| `MARK` | mark number (Button 2 held 0.5 s) |
| `RTC_SET` | new ISO-8601 UTC time |
| `DROPPED` | total records dropped so far |
| `PRUNED` | name of an older session (`S####`) deleted to keep 4 MB free on the card; its `.CSV` and `.CAN` are both gone |

### `C` close record (last line of a cleanly closed file)
`C,t_ms,clean,<reason>,records=N,dropped=N,can_frames=N,can_dropped=N`

## Raw CAN companion (`.CAN`, cm-can v1)
```
H,schema,cm-can,1
H,session,<n>
H,columns,F,t_ms,id,ide,dlc,data
F,<t_ms>,<id hex>,<E|S>,<dlc>,<data hex>
```
Real bus frames only. `t_ms` uses the same session clock as the CSV, and drops are counted in the CSV close record.

## Time
`t_ms` is monotonic milliseconds from session start, for replay. Wall-clock time is
`start_utc` plus `t_ms`, only when `rtc_valid` is 1. There's no coin cell yet, so the RTC
is lost at power-off and set again when a browser connects (`RTC_SET` event).
