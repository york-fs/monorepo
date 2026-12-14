"""List and download session files over the ESP32 USB mirror (link protocol Q1).

    python scripts/charger-monitor/cm_files.py --port PORT list
    python scripts/charger-monitor/cm_files.py --port PORT get --out DIR [--all | S0011.CSV ...]

The PC types Q1 requests, the ESP32 forwards them to the STM32, and the
replies come back on the mirror between the J1 and # lines. Every D1 chunk's
name, offset, length and CRC-32 is checked. The mirror occasionally damages
a line, so a request is retried up to 8 times. `get` prints and appends to
DIR/manifest.txt one "sha256 size name" line per file. An open session
answers E1,BUSY and is reported, not retried.

This exercises the STM32 file server and the UART link, not HTTP.
"""
import argparse
import base64
import hashlib
import sys
import time
import zlib
from pathlib import Path

from bench_serial import open_port

TRIES = 8
CHUNK = 3072


class Busy(Exception):
    pass


def ask(port, request: str, done, timeout: float = 2.0) -> list[str]:
    """Send one request and collect L1/D1/E1 lines until done(lines) is true."""
    port.reset_input_buffer()
    port.write(f"\n{request}\n".encode())
    lines, end = [], time.monotonic() + timeout
    while time.monotonic() < end:
        line = port.readline().decode(errors="replace").strip()
        if line.startswith(("L1,", "D1,", "E1,")):
            lines.append(line)
            if line.startswith("E1,") or done(lines):
                return lines
    raise TimeoutError(request)


def retry(fn, what: str):
    for attempt in range(1, TRIES + 1):
        try:
            return fn()
        except Busy:
            raise
        except (TimeoutError, ValueError) as e:
            print(f"  retry {attempt}/{TRIES} {what}: {e}", file=sys.stderr)
    raise SystemExit(f"failed: {what}")


def list_files(port) -> list[tuple[str, int, str, bool]]:
    files, start = [], 0
    while True:
        def page():
            lines = ask(port, f"Q1,LIST,{start}", lambda ls: ls[-1].startswith(("L1,MORE,", "L1,END,")))
            if lines[-1].startswith("E1,"):
                raise Busy(lines[-1])
            out = []
            for line in lines[:-1]:
                f = line.split(",")
                if len(f) != 5 or not f[1].startswith("S"):
                    raise ValueError(f"damaged list line {line!r}")
                out.append((f[1], int(f[2]), f[3], f[4] == "1"))
            return out, lines[-1]
        got, tail = retry(page, f"list from {start}")
        files += got
        if tail.startswith("L1,END,"):
            if int(tail.split(",")[2]) != len(files):
                raise SystemExit(f"list count mismatch: {tail} but {len(files)} lines")
            return files
        start = int(tail.split(",")[2])


def read_file(port, name: str) -> bytes:
    data = bytearray()
    while True:
        offset = len(data)

        def chunk():
            line = ask(port, f"Q1,READ,{name},{offset},{CHUNK}", lambda ls: True)[-1]
            if line.startswith("E1,"):
                raise Busy(line) if ",BUSY," in line else ValueError(line)
            f = line.split(",")
            if len(f) != 6 or f[1] != name or int(f[2]) != offset:
                raise ValueError(f"unexpected reply {line[:60]!r}")
            body = base64.b64decode(f[5], validate=True)
            if len(body) != int(f[3]) or f"{zlib.crc32(body):08x}" != f[4].lower():
                raise ValueError(f"bad chunk at {offset}")
            return body

        body = retry(chunk, f"{name} at {offset}")
        if not body:
            return bytes(data)
        data += body


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="ESP32 USB serial port, e.g. COM3 or /dev/cu.usbmodem101")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list")
    g = sub.add_parser("get")
    g.add_argument("names", nargs="*")
    g.add_argument("--all", action="store_true", help="every closed file on the card")
    g.add_argument("--out", required=True)
    a = ap.parse_args()

    with open_port(a.port) as port:
        time.sleep(0.5)
        if a.cmd == "list":
            for name, size, date, is_open in list_files(port):
                print(f"{name} {size:>10} {date}{'  OPEN' if is_open else ''}")
            return 0
        names = a.names
        if a.all:
            names = [n for n, _, _, is_open in list_files(port) if not is_open]
        out = Path(a.out)
        out.mkdir(parents=True, exist_ok=True)
        status = 0
        with open(out / "manifest.txt", "a", encoding="utf-8") as manifest:
            for name in names:
                t0 = time.monotonic()
                try:
                    data = read_file(port, name)
                except Busy as e:
                    print(f"{name}: {e}")
                    status = 1
                    continue
                (out / name).write_bytes(data)
                digest = hashlib.sha256(data).hexdigest()
                manifest.write(f"{digest} {len(data)} {name}\n")
                print(f"{digest} {len(data):>9} {name}  ({len(data) / 1024 / (time.monotonic() - t0):.0f} kB/s)")
    return status


if __name__ == "__main__":
    sys.exit(main())
