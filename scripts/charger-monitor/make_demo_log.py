"""Write a realistic invented charge session in cm-log v1 format, for working
on the history viewer without a real charge.

2 hours: CC then CV then Complete, current tapering, cell spread narrowing as
balancing works, temperatures rising and settling, a Mark, a segment fault
that clears, and a 3-minute gap where no data was fresh. Then the BMS goes
silent: 5 minutes of stale rows before the clean close, as the logger writes
them. The H records (and so the column list) are copied from a real firmware
log, so the layout always matches what the STM32 writes.

Usage: python scripts/charger-monitor/make_demo_log.py <real log S####.CSV> <out.csv>
"""
import math
import random
import sys

SEGS, CELLS = 5, 14


def main() -> int:
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    src, out = sys.argv[1], sys.argv[2]
    headers = [l.rstrip("\n") for l in open(src, encoding="utf-8") if l.startswith("H,")]
    headers = [h.replace("H,source,replay", "H,source,can").replace("H,rtc_valid,0", "H,rtc_valid,1") for h in headers]
    headers = [("H,start_utc,2026-11-16T18:30:00Z" if h.startswith("H,start_utc") else h) for h in headers]
    has_elc = any(h.startswith("H,columns,") and ",elc_q," in h for h in headers)
    rnd = random.Random(7)
    offset = [[rnd.uniform(-1, 1) for _ in range(CELLS)] for _ in range(SEGS)]
    lines = list(headers)
    events = []
    dur = 2 * 3600
    silent = 300  # logger.c CLOSE_AFTER_MS: rows go on, stale, until the close
    cv_at, done_at = 4200, 6900
    mark_at, fault_at, fault_clear = 3000, 5200, 5460
    gap = (1800, 1980)
    bal_prev = [None] * SEGS
    state_prev = None
    for t_row in range(dur + silent):
        tm = t_row * 1000
        if gap[0] <= t_row < gap[1]:
            continue
        # While the BMS is silent its groups are stale and keep their last values.
        t = min(t_row, dur - 1)
        q = 1 if t_row >= dur else 2
        if t_row == dur:
            for grp in ("bms_status", "bms_current", "bms_summary", "seg_A", "seg_B", "seg_C", "seg_D", "seg_E"):
                events.append((tm, f"E,{tm},QUALITY,{grp},stale"))
        if t < cv_at:
            state, amps = 0, 7.8 + 0.1 * math.sin(t / 50)
            base = 3600 + 540 * (t / cv_at) ** 0.8
        elif t < done_at:
            state = 1
            f = (t - cv_at) / (done_at - cv_at)
            amps, base = 7.8 * math.exp(-4 * f) + 0.15, 4140 + 30 * f
        else:
            state, amps, base = 2, 0.0, 4170
        spread = 60 * math.exp(-t / 2600) + 6  # balancing pulls the cells together
        if state != state_prev:
            events.append((tm, f"E,{tm},CHARGE_STATE,{['CC', 'CV', 'Complete'][state]}"))
            state_prev = state
        temp_rise = 9 * (1 - math.exp(-t / 1500)) * (0.4 if state == 2 else 1)
        row = [f"S,{tm},{q},{256 if fault_at <= t < fault_clear else 0},0"]
        ma = int(amps * 1000)
        row.append(f"{q},{ma},{ma - 40}")
        cells = []
        segs = []
        for s in range(SEGS):
            cv = [int(base + spread * offset[s][c] + 2 * math.sin(t / 30 + c)) for c in range(CELLS)]
            lo = min(cv)
            bal = sum(1 << c for c, v in enumerate(cv) if state > 0 and v > lo + 4)
            if bal != bal_prev[s]:
                events.append((tm, f"E,{tm},BALANCE,{'ABCDE'[s]},0x{bal:04X}"))
                bal_prev[s] = bal
            hot = 61 if (s == 2 and fault_at <= t < fault_clear) else None
            temps = [int(24 + temp_rise + (6 if bal else 0) + ch) for ch in range(4)]
            temps += [hot if (hot and ch == 9) else int(23 + temp_rise + ((s * 5 + ch * 3) % 5)) for ch in range(4, 18)]
            flags = 512 if (s == 2 and fault_at <= t < fault_clear) else 0
            segs.append(f"{q},{flags},{bal},0,{str(q) * 4}," + ",".join(map(str, cv)) + f",{str(q) * 3}," +
                        ",".join(map(str, temps)))
            cells += cv
        tmin = min(int(23 + temp_rise), 99)
        tmax = max(61 if fault_at <= t < fault_clear else int(27 + temp_rise), tmin)
        row.append(f"{q},{min(cells)},{max(cells)},{tmin},{tmax}")
        row.append(f"{1 if t_row >= dur else 2},{state}")
        row.append("2,5,12,0,288,287")
        if has_elc:  # logs from 0.5.0 on carry the Elcon charger after precharge
            row.append(f"2,0,{round(base * 70 / 100) * 100},{max(0, round(ma / 100) * 100)}")
        lines.append(",".join(row + segs))
        if t_row >= dur:
            continue  # nothing else happens while the BMS is silent
        if t == mark_at:
            events.append((tm, f"E,{tm},MARK,1"))
        if t == fault_at:
            events.append((tm, f"E,{tm},BMS_FLAGS,0x0100,Segment error"))
            events.append((tm, f"E,{tm},SEG_FLAGS,C,0x0200,Overtemperature"))
        if t == fault_clear:
            events.append((tm, f"E,{tm},BMS_FLAGS,0x0000,"))
            events.append((tm, f"E,{tm},SEG_FLAGS,C,0x0000,"))
        if t == gap[0] - 1:
            events.append((tm + 1000, f"E,{tm + 1000},QUALITY,bms_status,stale"))
        if t == gap[1]:
            events.append((tm, f"E,{tm},QUALITY,bms_status,fresh"))
    # merge events into time order (after the S row of the same second)
    body = [l for l in lines if not l.startswith("H,")]
    merged, ei = [], 0
    events.sort(key=lambda e: e[0])
    for l in body:
        t = int(l.split(",")[1])
        while ei < len(events) and events[ei][0] <= t:
            merged.append(events[ei][1])
            ei += 1
        merged.append(l)
    merged += [e[1] for e in events[ei:]]
    # records= counts every line written, the close record itself included (logger.c close_session).
    records = len(headers) + len(merged) + 1
    merged.append(f"C,{(dur + silent) * 1000},clean,bms_silent_5min,records={records},dropped=0,can_frames=0,can_dropped=0")
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(headers + merged) + "\n")
    print(f"wrote {out}: {len(body)} samples, {len(events)} events")
    return 0


if __name__ == "__main__":
    sys.exit(main())
