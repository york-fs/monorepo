# Vehicle hardware

## Accumulator (TSAC)

- Up to 6 segments, each 14s5p Molicel P45B, monitored by one `bms-segment` board. Full pack is 84s5p.
- Pack: ~302 V nominal, 352.8 V maximum (4.2 V/cell), ~6.8 kWh.
- Rated for ~250 A discharge. BMS overcurrent threshold (EEPROM config) is 225 A; rear inverter DC limit is 200 A.
- `bms-master` has a current sensor on each TSAC output line (TS+ and TS-). Each is checked individually for
  overcurrent and zero offset; cross-sensor plausibility is a TODO.
- Master to segment link is daisy-chained isolated I2C.

## Tractive system

- `tsac-distribution` is the TSAC's main LV connector board, distributing signals to the precharge, BMS and IMD.
- The TS box sits between the TSAC and inverter as the HVDC passthrough. It holds the discharge relay and 5k
  discharge resistor, and the HVD with its interlock. `ts-box-distribution` is its LV board.
- The precharge board (in the TSAC) drives AIR+, AIR-, the precharge relay and the TS box discharge relay, and senses
  their actual states. ACC and TS voltages are measured on an isolated section via taps either side of the AIRs.
- Precharge: 1k resistor into ~200 uF DC link capacitance (the `DtiHv550` curve model).
- IMD is a Bender ISOMETER IR155-3204. It doesn't latch; a separate hardware latching board latches the IMD and BMS
  fault outputs (rear shutdown causes `ImdLatch` and `BmsLatch`).
- TSAL boards (`tsal-led`, `tsal-ups`, `tsal-hv-detection`) have no firmware here. The UPS powers the TSAL LED, logic
  and HV detection boards while the LVMS is off.
- TSMS, LVMS and TSMPs are together on a side panel.

## Powertrain

- DTI HV-550 inverter driving a single EMRAX 228 MV (10 pole pairs, hence `ERPM_FACTOR = 10`) on the rear axle.
  Final drive ~3:1.
- DTI config (CAN messages, limits, 300 A max AC current) is only set via DTI's tool and isn't stored in the repo.
- Coolant loop cools both the inverter and motor; the rear runs the pump while the TS is active.
- `TsacFans` fuse exists in firmware but the fans aren't fitted.
- Throttle is a relative current command (percentage of max AC current). Control strategy and regen (currently a
  2 A brake current limit) are undecided, so treat them as provisional.

## Shutdown circuit

Series order:

1. LVMS, BSPD (rear)
2. Front distribution: dashboard e-stop, BOTS, inertia switch, front auxiliary
3. Rear distribution: shutdown latch board, left e-stop, right e-stop, HVD interlock, rear auxiliary, TSMS
4. TSAC distribution, precharge board (AIRs)
5. TS box discharge relay

- The latch board latches the IMD and BMS fault outputs. Reset only by toggling the LVMS or physical reset buttons.
- The inverter's HV connector interlocks are too high resistance for the loop, so they're measured indirectly (rear
  `DtiOk` sample, `InverterInterlock` cause).
- The BSPD has its own brake pressure sensor. Firmware only sees a brake pressure switch (read by the rear).

## Low-voltage system

- 12 V nominal lead acid battery (~12-14 V in practice).
- Each LVS circuit has a conventional fuse. The front and rear distribution boards sample the voltage after each fuse
  (5.7x divider) and flag a fuse as blown if it is well below the highest reading.
- `Dwin` LVS channel was intended for a DWIN display but is currently unused.

## Driver controls

- APPS: simple potentiometers. Only one is fitted, so the two-sensor implausibility check is a known gap.
- APPS calibrates on every boot: the driver pushes the pedal fully down and holds it for a couple of seconds.
- Cockpit has only the TS and RTD buttons (with LEDs), the dashboard e-stop and the RTD horn.

## Charging

- The TSAC is charged out of the car on a cart, by an Elcon HK-J-H440-10 controlled by `bms-master` over CAN.
- A separate charging board (`kicad/charger-distribution`), still in development, sends `StartChargeMessage`. Its
  firmware will eventually live in this repo.
- The `charger` firmware (charge-tester board) was only used to test the BMS charging algorithm, not on the real
  battery.

## Telemetry

- 915 MHz radio link from the rear board to the dashboard laptop. Range is over a mile at max power, but they are
  normally set to 5 dBm.
