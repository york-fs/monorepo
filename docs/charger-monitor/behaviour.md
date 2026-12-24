# Charger monitor behaviour

Product decisions for the charger cart monitor (`fw-u5g9`, `fw-esp32s3`).
The data formats are in [log-format.md](log-format.md) and
[link-protocol.md](link-protocol.md); flashing in [flashing.md](flashing.md).

## Scope

- Passive only: the monitor listens to the cart bus at 250 kbit/s and never
  transmits or acknowledges (FDCAN MON and DAR, the TX pad held as an input).
  PC replay feeds the same model and never reaches the bus.
- Out of scope: charger control, AMS configuration, SoC and time-to-full
  estimates, inferred charge phases and reconstructed pack voltage. Charge
  state and balancing are shown as the BMS reports them. Cell spread is
  calculated from the measured extrema.
- Charge control and the required cart indicators do not depend on the
  monitor (EV 7.2.4, T 11.9).
- The monitor keeps a cooperative main loop. FreeRTOS is for the future
  dashboard on the same platform.

## Devices on the cart bus

- **BMS master.** Status, current, summary, charge state and the five fitted
  segments (A-E of six slots; F is shown as not fitted). 14 cells per
  segment. Thermistor ch0-3 are balancer sensors and ch4-17 cell sensors;
  their physical positions are provisional, so channel numbers are shown.
- **Charge state.** The BMS value (CC, CV, Complete) is shown while 0x203 is
  under 3 s old. After that: "No charge status" with "Last: X, n s ago".
  "Not charging" is never inferred.
- **Current.** Two sensors (HV+, HV-) shown with equal weight and "Sign not
  yet confirmed" until a capture while charging settles the convention.
- **Precharge** (node 0x04). State, AIR+, AIR- and Precharge relays,
  and tractive voltage. Bit 0 of the relay and flag fields is ignored on the cart. A red FAULT tag only for fault flags; waiting
  and deactivation flags are notes. While the BMS charges, its heartbeat holds
  the AIRs closed but the precharge stays in Precheck and flags them, so "AIR+
  closed", "AIR- closed" and "Precharge sample voltage" only count as faults
  from 5 s after the last CC or CV.
- **Elcon HK-J-440-10.** Its 1 s status 0x18FF50E5 doubles as the heartbeat:
  online while under 3 s old, otherwise "Offline, n s ago" or "Not seen".
  Bits 0-2 (hardware, temperature, input voltage) are faults; battery not
  detected and communication timeout are normal when not charging. Its
  reported output voltage and current are shown. The BMS control frames to
  it (0x1806E5F4) are not decoded.

## LCD

- Light theme. Relays: filled is closed, outline is open. Red is only for
  faults reported by a device.
- Pages on the left knob: Overview, Pack, Diagnostics, Settings. Segment
  detail is a sub-page of Pack (a 2 x 4 busbar grid, one face at a time).
- A CAN controller that is not running reads "CAN fault" in the header and is
  restarted once a second.
- Header: BMS and precharge state on the left, the charger (status, output
  V/A or FAULT) and a REC tag on the right.
- Button 1 (PC0) is Back. Button 2 (PC1) is Mark and must be held 0.5 s.
  Bench controls are injected over the link (`K,` lines).
- Settings: SD state, used/free space, Format card with a confirm step, and
  raw CAN capture on/off. Settings live in the last internal flash page.
- Boot animation on power-up and external reset; skipped after a watchdog
  or software reset, and by user input. A Mark still reaches the open
  recording. Device faults do not skip it.
- IWDG with an 8 s timeout, which leaves room for slow SD operations. A hard
  fault resets at once and the next boot shows its address. The reset cause is
  on Diagnostics.

## SD logging

- A session starts at the first fresh BMS status and closes cleanly after
  5 minutes without one. Missing charge-state frames never close it. A
  power loss leaves a readable file without a close record.
- A failed 512-byte transfer is tried 3 times before it ends the session.
- One snapshot row a second, plus event rows (faults, charge state,
  precharge and relays, balancing, quality changes, Marks).
- Raw CAN companion file: available, off by default.
- The RTC is set from the browser clock. Until a coin cell is fitted, files
  record whether the clock was valid.
- Near full, the oldest closed sessions are deleted to keep 4 MiB free,
  never the open one or the one that filled the card.

## Web app (ESP32-S3)

- Hotspot `yfscharger`, password `formulastudent`, app at
  http://192.168.4.1. No captive portal.
- A client that falls behind misses snapshots; the others are not held up.
- Downloads are byte-identical to the card and never stall the live feed.
  The session being recorded cannot be downloaded until it closes.
- Live, Pack and Live graphs pages, plus the session history viewer. Graphs
  are built for laptop use.
- Chart conventions: highest cell dark solid, lowest dark dashed, spread
  shaded blue; hottest sensor dark, coolest blue, hottest balancer grey
  dashed. STALE and NO DATA in the headers when appropriate.
- Live graphs share one time window and cursor (1 min to 4 h, and All). The
  ESP32 keeps 1 Hz samples for up to 24 h in PSRAM, keyed by STM32 uptime;
  restarting either MCU starts a new history.
