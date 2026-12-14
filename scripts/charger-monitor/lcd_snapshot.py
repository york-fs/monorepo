r"""Save what the LCD is showing as a PNG, read over SWD while the firmware runs.

Uses ST-LINK_gdbserver in attach mode plus arm-none-eabi-gdb to read the LTDC
layer 1 framebuffer address and dump that buffer (800 x 480 RGB565), then writes
a PNG with the standard library only.

Do NOT use STM32_Programmer_CLI "mode=HOTPLUG" on a running board for this: its
connect sequence clears the NVIC interrupt enables (seen 17/11/2026), which stops
the UART and CAN interrupts until the next reset.

Usage: python scripts/charger-monitor/lcd_snapshot.py out.png [--clt DIR] [--gdbserver EXE] [--gdb EXE]

Tool paths default to STM32CubeCLT 1.22 at C:\ST\STM32CubeCLT_1.22.0 (Windows)
or /opt/ST/STM32CubeCLT_1.22.0 (macOS/Linux). Override with the options above
or the environment variables STM32CUBECLT, STLINK_GDBSERVER and GDB.
"""
import argparse
import os
import re
import struct
import subprocess
import sys
import tempfile
import time
import zlib

W, H = 800, 480
LTDC_L1_CFBAR = 0x400168AC  # LTDC_BASE_NS (0x40016800) + layer 1 (0x84) + CFBAR (0x28)
DEFAULT_CLT = r"C:\ST\STM32CubeCLT_1.22.0" if os.name == "nt" else "/opt/ST/STM32CubeCLT_1.22.0"
PORT = 61234


def png(path: str, raw: bytes) -> None:
    rows = bytearray()
    for y in range(H):
        rows.append(0)
        for (px,) in struct.iter_unpack("<H", raw[y * W * 2:(y + 1) * W * 2]):
            r, g, b = (px >> 11) & 0x1F, (px >> 5) & 0x3F, px & 0x1F
            rows += bytes(((r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2)))

    def chunk(tag: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data))

    data = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", W, H, 8, 2, 0, 0, 0))
    data += chunk(b"IDAT", zlib.compress(bytes(rows), 6)) + chunk(b"IEND", b"")
    with open(path, "wb") as f:
        f.write(data)


def main() -> int:
    ap = argparse.ArgumentParser(description="Save the LCD framebuffer as a PNG over SWD.")
    ap.add_argument("out", help="PNG file to write")
    ap.add_argument("--clt", default=os.environ.get("STM32CUBECLT", DEFAULT_CLT), help="STM32CubeCLT folder")
    ap.add_argument("--gdbserver", default=os.environ.get("STLINK_GDBSERVER"), help="ST-LINK_gdbserver executable")
    ap.add_argument("--gdb", default=os.environ.get("GDB", "arm-none-eabi-gdb"), help="arm-none-eabi-gdb executable")
    args = ap.parse_args()
    exe = ".exe" if os.name == "nt" else ""
    gdbserver = args.gdbserver or os.path.join(args.clt, "STLink-gdb-server", "bin", "ST-LINK_gdbserver" + exe)
    programmer_bin = os.path.join(args.clt, "STM32CubeProgrammer", "bin")
    server = subprocess.Popen(
        [gdbserver, "-p", str(PORT), "-d", "--attach", "-cp", programmer_bin],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    try:
        time.sleep(3)
        with tempfile.TemporaryDirectory() as d:
            raw_path = os.path.join(d, "fb.bin").replace("\\", "/")
            script = os.path.join(d, "snap.gdb")
            with open(script, "w") as f:
                f.write(f"""set pagination off
set confirm off
target extended-remote localhost:{PORT}
set $fb = *(unsigned int *){LTDC_L1_CFBAR:#x}
printf "FB=%08x\\n", $fb
dump binary memory {raw_path} $fb $fb+{W * H * 2}
detach
quit
""")
            out = subprocess.run([args.gdb, "-q", "-batch", "-x", script], capture_output=True, text=True, timeout=120)
            m = re.search(r"FB=([0-9a-f]{8})", out.stdout)
            if not m or not os.path.exists(raw_path):
                raise SystemExit("gdb read failed:\n" + out.stdout + out.stderr)
            raw = open(raw_path, "rb").read()
    finally:
        server.kill()
    if len(raw) != W * H * 2:
        raise SystemExit(f"framebuffer read was {len(raw)} bytes, expected {W * H * 2}")
    png(args.out, raw)
    print(f"framebuffer 0x{m.group(1)} -> {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
