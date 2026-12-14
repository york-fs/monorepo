#!/usr/bin/env python3
"""Static checks on the charger monitor sources and a built image.

    python3 fw-u5g9/check_image.py [BUILD_DIR ...]

Source checks: the passive FDCAN configuration (MON and DAR, PH13 an input,
no TX buffer registers) and the LTDC timing validated on the panel. For each
build directory (default build-release): vector table entries, memory
regions and the reserved settings page, and no ST HAL, LL, FreeRTOS or CAN
transmit symbols. Needs arm-none-eabi binutils. Exits non-zero on a failure.
"""
import re
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

FW = Path(__file__).resolve().parent

# LTDC register fields as written in src/hal/ltdc.cc (validated on the panel).
LTDC_EXPECTED = {"SSCR": (3, 2), "BPCR": (7, 15), "AWCR": (807, 495), "TWCR": (927, 508)}
# FDCAN transmit-side registers and fields. None may appear in our sources.
FDCAN_TX_TOKENS = r"\b(TXBAR|TXBC|TXBCR|TXBRP|TXBTO|TXBCF|TXBTIE|TXBCIE|TXEFC|TXEFS|TXEFA|TXFQS|TXBUF)\b"
FORBIDDEN_SYMBOLS = [
    (r"^HAL_\w+", "ST HAL"),
    (r"^LL_\w+", "ST LL"),
    (r"^(x|v|pv|ux)(Task|Queue|Semaphore|Timer|Event|Stream|Port)\w*", "FreeRTOS"),
    (r"(?i)fdcan(::|_)?\w*?(tx|transmit|send)", "CAN transmit"),
    # CAN-scoped only: the ESP32 link legitimately has hal::uart::transmit.
    (r"(?i)\bcan(::|_)\w*(tx|transmit|send)", "CAN transmit"),
]
FORBIDDEN_MAP = r"(stm32u5xx_hal|stm32u5xx_ll|freertos|FreeRTOS-Kernel)"


# ---- image checks ------------------------------------------------------------

def symbols(elf: Path) -> dict[str, tuple[int, str]]:
    out = subprocess.run(["arm-none-eabi-nm", "-C", str(elf)], capture_output=True, text=True).stdout
    table = {}
    for line in out.splitlines():
        m = re.match(r"^([0-9a-fA-F]+)?\s+(\w)\s+(.+)$", line)
        if m:
            table.setdefault(m.group(3), (int(m.group(1), 16) if m.group(1) else 0, m.group(2)))
    return table


def vector_names() -> list[str]:
    """Handler names in vector-table order, from the startup file."""
    text = (FW / "system" / "startup_stm32u5g9xx.s").read_text()
    body = text[text.index("g_pfnVectors:"):]
    body = body[:body.index(".size")]
    return re.findall(r"\.word\s+(\w+)", body)


def handlers_in_sources() -> tuple[set[str], set[str]]:
    defined, enabled = set(), set()
    for p in (FW / "src").rglob("*"):
        if p.suffix not in (".c", ".cc"):
            continue
        t = p.read_text(encoding="utf-8", errors="replace")
        defined |= set(re.findall(r"void\s+(\w+_(?:IRQ)?Handler)\s*\(\s*(?:void)?\s*\)\s*\{", t))
        enabled |= {f"{m}_IRQHandler" for m in re.findall(r"(?:irq_enable|NVIC_EnableIRQ)\s*\(\s*(\w+?)_IRQn", t)}
    return defined, enabled


def check_vectors(elf: Path) -> tuple[bool, str]:
    names = vector_names()
    syms = symbols(elf)
    default = syms.get("Default_Handler", (None,))[0]
    with tempfile.TemporaryDirectory() as d:
        raw = Path(d) / "vec.bin"
        subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", "-j", ".isr_vector", str(elf), str(raw)], check=True)
        words = struct.unpack(f"<{raw.stat().st_size // 4}I", raw.read_bytes())
    # Vector 0 is the stack pointer; names[0] is _estack.
    if len(words) < len(names):
        return False, f"vector table has {len(words)} words, startup lists {len(names)}"
    defined, enabled = handlers_in_sources()
    problems, in_use = [], []
    for name in sorted(defined | enabled):
        if name not in names:
            problems.append(f"{name} is not in the vector table")
            continue
        entry = words[names.index(name)] & ~1
        addr, kind = syms.get(name, (None, "?"))
        if name not in defined:
            problems.append(f"{name}: IRQ enabled but no handler defined")
        elif default is not None and entry == default & ~1:
            problems.append(f"{name}: vector falls back to Default_Handler")
        elif addr is None or kind in ("W", "w") or entry != addr & ~1:
            problems.append(f"{name}: vector 0x{entry:08x} does not match the strong symbol")
        else:
            in_use.append(name)
    return not problems, ("handlers: " + ", ".join(in_use)) + ("" if not problems else "\n    " + "\n    ".join(problems))


def regions() -> dict[str, tuple[int, int]]:
    text = (FW / "system" / "STM32U5G9xx_FLASH.ld").read_text()
    out = {}
    for name, origin, length in re.findall(r"^\s*(\w+)\s*\([rwx]+\)\s*:\s*ORIGIN\s*=\s*(0x[0-9A-Fa-f]+),\s*LENGTH\s*=\s*(\d+)K",
                                           text, re.M):
        out[name] = (int(origin, 16), int(length) * 1024)
    return out


def check_memory(elf: Path, bin_path: Path) -> tuple[bool, str]:
    mem = regions()
    out = subprocess.run(["arm-none-eabi-objdump", "-h", str(elf)], capture_output=True, text=True).stdout
    lines = out.splitlines()
    sections = []
    for i, line in enumerate(lines):
        m = re.match(r"\s*\d+\s+(\S+)\s+([0-9a-f]+)\s+([0-9a-f]+)\s+([0-9a-f]+)", line)
        if m and i + 1 < len(lines):
            flags = lines[i + 1]
            size, vma, lma = (int(m.group(k), 16) for k in (2, 3, 4))
            if size and "ALLOC" in flags:
                sections.append((m.group(1), size, vma, lma, "LOAD" in flags))
    problems = []
    used = {k: 0 for k in mem}  # span from the region origin, as the linker reports it
    set_lo, set_len = mem["SETTINGS"]
    for name, size, vma, lma, load in sections:
        for label, addr in (("VMA", vma), ("LMA", lma)) if load else (("VMA", vma),):
            if addr < set_lo + set_len and addr + size > set_lo:
                problems.append(f"{name} {label} 0x{addr:08x} overlaps the settings page")
        for region, (origin, length) in mem.items():
            if origin <= vma < origin + length:
                if vma + size > origin + length:
                    problems.append(f"{name} ends past {region}")
                used[region] = max(used[region], vma + size - origin)
            if load and lma != vma and origin <= lma < origin + length:
                used[region] = max(used[region], lma + size - origin)
    flash_origin, flash_len = mem["FLASH"]
    if bin_path.exists() and bin_path.stat().st_size > flash_len:
        problems.append(f"{bin_path.name} is {bin_path.stat().st_size} B, past the FLASH region")
    if used.get("SETTINGS"):
        problems.append(f"{used['SETTINGS']} B placed in SETTINGS")
    summary = ", ".join(f"{r} {used[r]:,}/{mem[r][1]:,} B ({100 * used[r] / mem[r][1]:.1f}%)"
                        for r in ("FLASH", "RAM") if r in mem)
    return not problems, summary + ("" if not problems else "\n    " + "\n    ".join(problems))


def check_dependencies(elf: Path, map_path: Path) -> tuple[bool, str]:
    problems = []
    for sym in symbols(elf):
        for pattern, what in FORBIDDEN_SYMBOLS:
            if re.search(pattern, sym):
                problems.append(f"{what}: {sym}")
    if map_path.exists():
        hits = sorted(set(m.group(0) for m in re.finditer(r"(?i)\S*" + FORBIDDEN_MAP + r"\S*",
                                                          map_path.read_text(errors="replace"))))
        problems += [f"map input: {h}" for h in hits[:10]]
    return not problems, ("no HAL, LL, FreeRTOS or CAN transmit symbols" if not problems
                          else "\n    " + "\n    ".join(problems[:20]))


# ---- source checks -----------------------------------------------------------

def check_passive_can() -> tuple[bool, str]:
    problems = []
    for p in (FW / "src").rglob("*"):
        if p.suffix in (".c", ".cc", ".h", ".hh"):
            for n, line in enumerate(p.read_text(encoding="utf-8", errors="replace").splitlines(), 1):
                if re.search(FDCAN_TX_TOKENS, line):
                    problems.append(f"{p.relative_to(FW)}:{n}: {line.strip()}")
    fdcan = (FW / "src/hal/fdcan.cc").read_text()
    if not re.search(r"FDCAN_CCCR_MON\s*\|\s*FDCAN_CCCR_DAR", fdcan):
        problems.append("fdcan.cc no longer sets MON | DAR (bus monitoring, no retransmission)")
    board = (FW / "src/charger-monitor/board.cc").read_text()
    if not re.search(r"configure\(GPIOH,\s*1u\s*<<\s*13,\s*Mode::Input", board):
        problems.append("board.cc: PH13 (CAN TX pad) is no longer an input")
    if re.search(r"configure\(GPIOH,\s*[^;]*13[^;]*Mode::Alternate", board):
        problems.append("board.cc: PH13 configured as an alternate function")
    return not problems, ("MON|DAR set, PH13 input, no TX buffer registers referenced" if not problems
                          else "\n    " + "\n    ".join(problems))


def check_ltdc() -> tuple[bool, str]:
    text = (FW / "src/hal/ltdc.cc").read_text()
    problems = []
    for reg, (hi, lo) in LTDC_EXPECTED.items():
        m = re.search(rf"LTDC->{reg}\s*=\s*\((\d+)u\s*<<\s*16\)\s*\|\s*(\d+)u", text)
        if not m:
            problems.append(f"{reg} assignment not found")
        elif (int(m.group(1)), int(m.group(2))) != (hi, lo):
            problems.append(f"{reg} = {m.group(1)}/{m.group(2)}, expected {hi}/{lo}")
    return not problems, ("SSCR 3/2, BPCR 7/15, AWCR 807/495, TWCR 927/508" if not problems
                          else "\n    " + "\n    ".join(problems))


def main() -> int:
    builds = [Path(a) for a in sys.argv[1:]] or [FW / "build-release"]
    plan = [("passive CAN", check_passive_can), ("LTDC timing", check_ltdc)]
    for b in builds:
        elf, mp, bn = b / "charger-monitor.elf", b / "charger-monitor.map", b / "charger-monitor.bin"
        if not elf.exists():
            print(f"FAIL  {b}: no charger-monitor.elf")
            return 1
        plan += [(f"{b.name}: vectors", lambda e=elf: check_vectors(e)),
                 (f"{b.name}: memory", lambda e=elf, n=bn: check_memory(e, n)),
                 (f"{b.name}: dependencies", lambda e=elf, m=mp: check_dependencies(e, m))]
    failed = 0
    for name, fn in plan:
        ok, detail = fn()
        failed += not ok
        print(f"{'PASS' if ok else 'FAIL'}  {name:22} {detail}", flush=True)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
