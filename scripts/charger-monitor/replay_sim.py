"""Simulated BMS + precharge CAN traffic, injected into the monitor as replay lines.

Frames are encoded exactly as fw-f103 (checked at 003fed1) encodes them
(fw-f103/src/hal/can.hh ID layout, fw-f103/src/bms/can_messages.cc and
fw-f103/src/precharge/can_messages.cc)
and sent at the real rates: BMS status and precharge status every 20 ms, current and
summary every 50 ms, one segment slot (summary + 4 voltage + 3 temperature frames)
every 50 ms across 10 slots, charge state every 1 s while in charge mode, and the
Elcon charger's status (0x18FF50E5, fw-f103/src/bms/elcon.hh) every 1 s.

The STM32 receives them over the ESP32 USB link as "R,<id>,E,<dlc>,<hex>" lines.
They never touch the CAN bus. The values are invented for UI work; they are not
a model of the real pack.

Usage examples (use the ESP-IDF venv python, which has pyserial):
    python scripts/charger-monitor/replay_sim.py --seconds 30                      # charging, CV, balancing
    python scripts/charger-monitor/replay_sim.py --fault C                         # segment C overtemperature
    python scripts/charger-monitor/replay_sim.py --drop-seg D                      # segment D stops reporting
    python scripts/charger-monitor/replay_sim.py --bms-silent-after 5              # BMS goes quiet after 5 s
    python scripts/charger-monitor/replay_sim.py --charge none --precharge idle    # parked, not charging
    python scripts/charger-monitor/replay_sim.py --charger fault                   # Elcon reports overtemperature
    python scripts/charger-monitor/replay_sim.py --charger-silent-after 10         # Elcon goes quiet after 10 s
"""
import argparse
import math
import struct
import sys
import threading
import time

from bench_serial import open_port

BMS, PRECHARGE, ELCON = 0x03, 0x04, 0xE5
SLOTS, FITTED, CELLS = 10, 5, 14


def ext_id(priority: int, packet: int, node: int, sub: int = 0) -> int:
    return (priority << 26) | (sub << 18) | (packet << 8) | node


def line(fid: int, data: bytes) -> bytes:
    return f"R,{fid:08X},E,{len(data)},{data.hex().upper()}\n".encode()


class Sim:
    def __init__(self, a: argparse.Namespace):
        self.a = a
        self.t0 = time.monotonic()
        self.fault_seg = "ABCDEF".index(a.fault) if a.fault else None
        self.drop_seg = "ABCDEF".index(a.drop_seg) if a.drop_seg else None

    def t(self) -> float:
        return time.monotonic() - self.t0

    def bms_alive(self) -> bool:
        return self.a.bms_silent_after is None or self.t() < self.a.bms_silent_after

    # ---- pack state (invented, smooth, deterministic) ----
    def cell_mv(self, seg: int, cell: int) -> int:
        base = {"CC": 3980, "CV": 4140, "Complete": 4180, "none": 3900}[self.a.charge]
        wobble = 6 * math.sin(self.t() * 0.7 + seg * 1.3 + cell * 0.9)
        offset = ((seg * 7 + cell * 13) % 23) - 11  # fixed cell-to-cell imbalance, mV
        return int(base + offset + wobble)

    def therm_c(self, seg: int, ch: int) -> int:
        if ch < 4:  # balancer board thermistors
            return 34 + ch if self.balancing() else 26
        if ch < 4 + 14:
            t = 24 + ((seg * 5 + ch * 3) % 7)
            if self.fault_seg == seg and ch == 9:
                t = 61
            return t
        return -128  # not fitted: INT8_MIN sentinel

    def balancing(self) -> bool:
        return self.a.charge in ("CV", "Complete")

    def balance_bits(self, seg: int) -> int:
        if not self.balancing():
            return 0
        vs = [self.cell_mv(seg, c) for c in range(CELLS)]
        lo = min(vs)
        return sum(1 << c for c, v in enumerate(vs) if v > lo + 12)

    # ---- frames ----
    def bms_status(self) -> bytes:
        flags = (1 << 8) if self.fault_seg is not None else 0  # SegmentError
        return line(ext_id(2, 0x200, BMS), struct.pack(">HI", flags, 0))

    def bms_current(self) -> bytes:
        ma = {"CC": 7800, "CV": 2400, "Complete": 150, "none": 0}[self.a.charge]
        ma += int(40 * math.sin(self.t() * 2))
        return line(ext_id(4, 0x201, BMS), struct.pack(">ii", ma, ma - 35))

    def bms_summary(self) -> bytes:
        segs = [s for s in range(FITTED) if s != self.drop_seg]
        vs = [self.cell_mv(s, c) for s in segs for c in range(CELLS)]
        ts = [self.therm_c(s, ch) for s in segs for ch in range(4, 18)]
        return line(ext_id(4, 0x202, BMS), struct.pack(">HHbb", min(vs), max(vs), min(ts), max(ts)))

    def charging(self) -> bytes:
        state = {"CC": 0, "CV": 1, "Complete": 2}[self.a.charge]
        return line(ext_id(5, 0x203, BMS), bytes([state]))

    def segment(self, seg: int) -> list[bytes]:
        if seg == self.drop_seg:
            return []
        out = []
        sub = lambda g: (seg << 2) | g  # noqa: E731
        if seg < FITTED:
            flags = (1 << 9) if seg == self.fault_seg else 0  # Overtemperature
            volts = [self.cell_mv(seg, c) for c in range(CELLS)] + [0xFFFF, 0xFFFF]
            temps = [self.therm_c(seg, ch) for ch in range(24)]
            bal = self.balance_bits(seg)
        else:
            flags = 1 << 0  # Disconnected
            volts = [0xFFFF] * 16
            temps = [-128] * 24
            bal = 0
        out.append(line(ext_id(5, 0x250, BMS, sub(0)), struct.pack(">HHHH", flags, 0, bal, 0)))
        for g in range(4):
            out.append(line(ext_id(5, 0x251, BMS, sub(g)), struct.pack(">4H", *volts[g * 4:g * 4 + 4])))
        for g in range(3):
            out.append(line(ext_id(5, 0x252, BMS, sub(g)), struct.pack(">8b", *temps[g * 8:g * 8 + 8])))
        return out

    def elcon(self) -> bytes:
        # Status byte: 0 HW failure, 1 overtemp, 2 input voltage, 3 battery not detected, 4 comm timeout
        mode = self.a.charger
        if mode == "auto":
            mode = "online" if self.a.charge in ("CC", "CV") else "idle"
        if mode == "online":
            dv = sum(self.cell_mv(s, c) for s in range(FITTED) for c in range(CELLS)) // 100
            da = {"CC": 78, "CV": 24}.get(self.a.charge, 0)
            flags = 0
        elif mode == "fault":
            dv, da, flags = 0, 0, 1 << 1
        else:  # idle: powered, no BMS commands, no battery output
            dv, da, flags = 0, 0, (1 << 3) | (1 << 4)
        return line(ext_id(6, 0x350, ELCON, 0x3F), struct.pack(">HHB3x", dv, da, flags))

    def precharge(self) -> bytes:
        mode = self.a.precharge
        if mode == "auto":
            mode = "charge" if self.a.charge in ("CC", "CV") else "idle"
        if mode == "charge":
            # The BMS charge heartbeat closes both AIRs, but the state machine stays
            # in Precheck and flags them, the open discharge relay and the voltage.
            pv, tv, flags, relays, state = 288, 288, 0b111101, 0b1100, 1
        elif mode == "active":
            pv, tv, flags, relays, state = 287, 288, 0, 0b1100, 5  # AIR+ AIR- closed, Active
        elif mode == "fault":
            pv, tv, flags, relays, state = 140, 288, 1 << 12, 0b0001, 1  # Slow deviation, back to Precheck
        else:
            pv, tv, flags, relays, state = 0, 0, 1 << 6, 0b0000, 2  # Standby, WaitingActivation
        return line(ext_id(1, 0x200, PRECHARGE), struct.pack(">HHHBB", pv, tv, flags, relays, state))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="ESP32 USB serial port, e.g. COM3 or /dev/cu.usbmodem101")
    ap.add_argument("--seconds", type=float, default=30.0, help="0 = run until Ctrl+C")
    ap.add_argument("--charge", choices=["CC", "CV", "Complete", "none"], default="CV")
    ap.add_argument("--precharge", choices=["auto", "charge", "active", "idle", "fault", "none"], default="auto",
                    help="auto = charge while CC/CV, idle otherwise; active = as on the car")
    ap.add_argument("--charger", choices=["auto", "online", "idle", "fault", "none"], default="auto",
                    help="Elcon status: auto = online while CC/CV, idle otherwise")
    ap.add_argument("--charger-silent-after", type=float, help="stop the Elcon frames after this many seconds")
    ap.add_argument("--fault", choices=list("ABCDE"), help="segment reporting Overtemperature")
    ap.add_argument("--drop-seg", choices=list("ABCDE"), help="segment whose frames are never sent")
    ap.add_argument("--bms-silent-after", type=float, help="stop all BMS frames after this many seconds")
    ap.add_argument("--show", action="store_true", help="print the monitor's # diagnostic lines")
    ap.add_argument("--save", help="append every received line to this file (for soak_summary.py)")
    ap.add_argument(
        "--keys",
        default="",
        help='bench controls, "<seconds>:<key>" separated by spaces, e.g. "3:L+ 5:R+ 6:RP 9:BACK". '
        "Keys: L+ L- LP R+ R- RP BACK MARK (left/right knob turn and press, Button 1, Button 2)",
    )
    ap.add_argument("--set-time", action="store_true", help="send this PC's clock (as the web page does)")
    a = ap.parse_args()
    keys = sorted((float(t), k) for t, k in (item.split(":", 1) for item in a.keys.split()))

    sim = Sim(a)
    port = open_port(a.port, timeout=0.1)
    save = open(a.save, "a", encoding="utf-8", buffering=1) if a.save else None
    stop = threading.Event()

    def reader() -> None:
        while not stop.is_set():
            raw = port.readline()
            if not raw:
                continue
            if save:
                save.write(raw.decode(errors="replace").rstrip("\r\n") + "\n")
            if raw.startswith(b"#"):
                if a.show:
                    print(raw.decode(errors="replace").rstrip(), flush=True)
            elif raw.startswith(b"J1,"):
                pass  # live snapshot lines, mirrored by the ESP32
            elif not raw.startswith(b"F,"):
                # Anything else is the ESP32 itself (boot log, panic): always show it.
                print("ESP32>", raw.decode(errors="replace").rstrip(), flush=True)

    rx = threading.Thread(target=reader, daemon=True)
    rx.start()

    tick = 0  # 10 ms ticks
    slot = 0
    next_t = time.monotonic()
    try:
        while a.seconds == 0 or sim.t() < a.seconds:
            out: list[bytes] = []
            alive = sim.bms_alive()
            if tick % 2 == 0:
                if alive:
                    out.append(sim.bms_status())
                if a.precharge != "none":
                    out.append(sim.precharge())
            if tick % 5 == 0 and alive:
                out += [sim.bms_current(), sim.bms_summary()]
                out += sim.segment(slot)
                slot = (slot + 1) % SLOTS
            if tick % 100 == 0 and alive and a.charge != "none":
                out.append(sim.charging())
            if (tick % 100 == 50 and a.charger != "none"
                    and (a.charger_silent_after is None or sim.t() < a.charger_silent_after)):
                out.append(sim.elcon())
            while keys and keys[0][0] <= sim.t():
                out.append(f"K,{keys.pop(0)[1]}\n".encode())
            if a.set_time and tick == 100:  # 1 s in, after any line lost at port open
                out.append(f"T,{int(time.time() * 1000)}\n".encode())
            if out:
                # Leading newline: defensive, so a byte damaged on the wire at the
                # start of a burst can only spoil an empty line.
                port.write(b"\n" + b"".join(out))
            tick += 1
            next_t += 0.010
            time.sleep(max(0.0, next_t - time.monotonic()))
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        rx.join(timeout=1)
        port.close()
        if save:
            save.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
