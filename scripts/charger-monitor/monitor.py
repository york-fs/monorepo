"""Read the monitor's text stream from the ESP32 USB serial port.

Usage:
    python scripts/charger-monitor/monitor.py --port PORT [--seconds 10] [--save capture.txt] [--summary-only]

Lines starting with "F," are raw CAN frames (t_ms, id, E/S, dlc, data hex);
lines starting with "#" are the once-a-second diagnostics. --save writes every
line received, so the file doubles as a CAN capture for replay.

Needs pyserial; the ESP-IDF Python environment already has it.
"""
import argparse
import sys
import time

from bench_serial import open_port


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True, help="ESP32 USB serial port, e.g. COM3 or /dev/cu.usbmodem101")
    ap.add_argument("--seconds", type=float, default=10.0, help="0 = run until Ctrl+C")
    ap.add_argument("--save", help="append every received line to this file")
    ap.add_argument("--summary-only", action="store_true", help="hide raw F, frame lines on screen")
    args = ap.parse_args()

    out = open(args.save, "a", encoding="utf-8", buffering=1) if args.save else None
    frames = 0
    end = time.monotonic() + args.seconds if args.seconds > 0 else None
    try:
        with open_port(args.port) as port:
            while end is None or time.monotonic() < end:
                raw = port.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").rstrip("\r\n")
                if out:
                    out.write(line + "\n")
                if line.startswith("F,"):
                    frames += 1
                    if args.summary_only:
                        continue
                print(line, flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        if out:
            out.close()
    print(f"-- {frames} raw frame lines received", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
