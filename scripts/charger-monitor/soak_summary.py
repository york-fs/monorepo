"""Summarise a soak capture from monitor.py --save.

Reads the once-a-second "# soak:" lines plus the boot banners and link
counters, and prints the worst values over the whole run.

Usage: python scripts/charger-monitor/soak_summary.py capture.txt
"""
import re
import sys

SOAK = re.compile(
    r"# soak: up=(\d+)s loop=([\d.]+)/([\d.]+)ms sd=([\d.]+)/([\d.]+)ms files=([\d.]+)/([\d.]+)ms "
    r"lcd=([\d.]+)/([\d.]+)ms passes=(\d+) load=(\d+)% stack=(\d+)/(\d+)B log=(\w+) rec=(\d+) drop=(\d+) "
    r"candrop=(\d+)(?: lcdstall=(\d+))?")
COUNTERS = re.compile(r"# (replay|decode|t=\d+ can):(.*)")


def main() -> int:
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    soak, boots, counters = [], [], {}
    for line in open(sys.argv[1], encoding="utf-8", errors="replace"):
        line = line.rstrip()
        if line.startswith("# charger monitor") and "reset:" in line:
            boots.append(line.split("reset:")[1].split(",")[0].strip())
        elif m := SOAK.match(line):
            soak.append(m.groups())
        elif m := COUNTERS.match(line):
            key = "can" if m.group(1).startswith("t=") else m.group(1)
            values = dict(re.findall(r"(\w+)=(\d+)", m.group(2)))
            counters.setdefault(key, [values, values])[1] = values
    if not soak:
        print("no '# soak:' lines found")
        return 1
    col = lambda i, f=float: [f(s[i]) for s in soak]
    up = col(0, int)
    print(f"soak lines: {len(soak)}, uptime {up[0]}..{up[-1]} s, boots/resets seen: {len(boots)} {boots}")
    restarts = sum(1 for a, b in zip(up, up[1:]) if b < a)
    print(f"uptime went backwards {restarts} times (resets during the capture)")
    for name, i in (("loop", 2), ("sd", 4), ("files", 6), ("lcd", 8)):
        print(f"worst {name:5} pass: {max(col(i - 1)):8.1f} ms in one second, {max(col(i)):8.1f} ms since boot")
    loads = col(10, int)
    print(f"passes/s: min {min(col(9, int))}, load: mean {sum(loads) / len(loads):.0f} %, max {max(loads)} %")
    print(f"stack high-water: {max(col(11, int))} of {soak[-1][12]} B")
    print(f"log: last state {soak[-1][13]}, records {soak[-1][14]}, dropped max {max(col(15, int))}, "
          f"CAN dropped max {max(col(16, int))}"
          + (f", lcdstall max {max(int(s[17]) for s in soak if s[17] is not None)}"
             if any(s[17] is not None for s in soak) else ""))
    for key, (first, last) in counters.items():
        changed = {k: f"{first.get(k)}->{v}" for k, v in last.items() if first.get(k) != v}
        print(f"{key} counters changed: {changed or 'none'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
