"""Cross-platform launcher for the telemetry dashboard.

Started by "Launch Dashboard (Mac).command" or "Launch Dashboard (Windows).bat", which run it inside the dashboard's
uv environment. It:

  1. builds the frontend in a per-user cache folder (only when the source has changed), so no node_modules or build
     output ends up in the repo,
  2. finds the telemetry radio by listening on each USB-serial port for valid telemetry frames,
  3. starts the dashboard server and opens it in the browser.

With no radio plugged in, it starts in demo mode instead.

Optional environment overrides:
  YFS_SERIAL_PORT     serial port to use, e.g. COM5 or /dev/cu.usbserial-1234 (skips the search)
  YFS_PORT            web server port (default 8000)
  DASHBOARD_LOG_DIR   where event logs and recordings go (default: Documents/YFS Dashboard Logs)
"""

import hashlib
import os
import shutil
import socket
import subprocess
import sys
import threading
import time
import webbrowser
from pathlib import Path

import serial
import serial.tools.list_ports

DASHBOARD_DIR = Path(__file__).resolve().parent.parent
FRONTEND_SRC = DASHBOARD_DIR / "frontend"
BAUD_RATE = 115200

# How long to listen on each port for telemetry. The car sends a frame every 100 ms.
PROBE_SECONDS = 1.5

# USB-serial adapter chip vendors, tried before anything else.
USB_UART_VENDORS = {
    0x0403,  # FTDI
    0x10C4,  # Silicon Labs CP210x
    0x1A86,  # WCH CH340
    0x067B,  # Prolific
}

# ST-Link programmers also show up as serial ports, but are never the radio.
ST_VENDOR = 0x0483
ST_LINK_PRODUCTS = {0x3744, 0x3748, 0x374B, 0x374D, 0x374E, 0x374F, 0x3752, 0x3753, 0x3754, 0x3757}


def cache_dir() -> Path:
    if sys.platform == "win32":
        base = Path(os.environ.get("LOCALAPPDATA", Path.home() / "AppData" / "Local"))
    elif sys.platform == "darwin":
        base = Path.home() / "Library" / "Caches"
    else:
        base = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache"))
    return base / "yfs-dashboard"


def fail(message: str):
    print(f"\n[X] {message}")
    sys.exit(1)


# ── Frontend ──────────────────────────────────────────────────────────────────


def source_files(root: Path):
    for path in sorted(root.rglob("*")):
        relative = path.relative_to(root)
        if relative.parts[0] in ("node_modules", "dist") or not path.is_file():
            continue
        yield path, relative


def source_hash(root: Path) -> str:
    digest = hashlib.sha256()
    for path, relative in source_files(root):
        digest.update(relative.as_posix().encode())
        digest.update(path.read_bytes())
    return digest.hexdigest()


def find_pnpm() -> list[str]:
    if pnpm := shutil.which("pnpm"):
        return [pnpm]
    if corepack := shutil.which("corepack"):
        return [corepack, "pnpm"]
    if shutil.which("node"):
        fail("pnpm is not installed. Install it with:  npm install -g pnpm")
    fail("Node.js is not installed. Get the LTS version from https://nodejs.org, then run:  npm install -g pnpm")


def build_frontend(cache: Path):
    build = cache / "frontend"
    stamp = build / ".source-hash"
    wanted = source_hash(FRONTEND_SRC)
    if (build / "dist" / "index.html").is_file() and stamp.is_file() and stamp.read_text() == wanted:
        print("Frontend up to date.")
        return

    # Replace the copied source but keep node_modules, so reinstalling is quick.
    build.mkdir(parents=True, exist_ok=True)
    for entry in build.iterdir():
        if entry.name != "node_modules":
            shutil.rmtree(entry) if entry.is_dir() else entry.unlink()
    for path, relative in source_files(FRONTEND_SRC):
        (build / relative).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(path, build / relative)

    pnpm = find_pnpm()
    print("Installing frontend packages...")
    if subprocess.run([*pnpm, "install", "--frozen-lockfile", "--silent"], cwd=build).returncode != 0:
        fail("Installing frontend packages failed (see above).")
    print("Building frontend...")
    if subprocess.run([*pnpm, "run", "build-only"], cwd=build).returncode != 0:
        fail("Frontend build failed (see above).")
    stamp.write_text(wanted)


# ── Radio ─────────────────────────────────────────────────────────────────────


def candidate_ports() -> list:
    ports = []
    for port in serial.tools.list_ports.comports():
        name = f"{port.description} {port.product or ''}".lower()
        if port.vid is None:
            continue  # Bluetooth, debug consoles and other built-in ports
        if (port.vid == ST_VENDOR and port.pid in ST_LINK_PRODUCTS) or "stlink" in name or "st-link" in name:
            continue
        ports.append(port)
    ports.sort(key=lambda port: (port.vid not in USB_UART_VENDORS, port.device))
    return ports


def hears_telemetry(device: str) -> bool:
    """Listens on a port and returns whether a frame with a valid CRC arrives."""
    from main import cobs_unstuff, pad_data, stm_crc

    try:
        with serial.Serial(device, BAUD_RATE, timeout=0.1) as port:
            buffer = bytearray()
            deadline = time.monotonic() + PROBE_SECONDS
            while time.monotonic() < deadline:
                buffer += port.read(256)
                while b"\x00" in buffer:
                    frame, _, rest = buffer.partition(b"\x00")
                    buffer = bytearray(rest)
                    unstuffed = cobs_unstuff(frame)
                    if len(unstuffed) > 4 and stm_crc(pad_data(unstuffed)) == 0:
                        return True
    except (serial.SerialException, OSError) as error:
        print(f"   {device}: couldn't open ({error})")
    return False


def describe(port) -> str:
    return f"{port.device} ({port.description})"


def find_radio() -> str | None:
    if chosen := os.environ.get("YFS_SERIAL_PORT"):
        print(f"Using serial port {chosen} (from YFS_SERIAL_PORT).")
        return chosen

    ports = candidate_ports()
    if not ports:
        return None

    print("Looking for the radio on: " + ", ".join(describe(port) for port in ports))
    for port in ports:
        if hears_telemetry(port.device):
            print(f"Radio found on {describe(port)} - receiving telemetry.")
            return port.device

    # Nothing transmitting yet (car off?). Use the most likely port and wait for it.
    port = ports[0]
    print(f"No telemetry heard yet - using {describe(port)}.")
    print("   Data will appear once the car is powered. If it's the wrong port, set YFS_SERIAL_PORT.")
    return port.device


# ── Server ────────────────────────────────────────────────────────────────────


def port_in_use(port: int) -> bool:
    with socket.socket() as sock:
        sock.settimeout(0.5)
        return sock.connect_ex(("127.0.0.1", port)) == 0


def open_browser_when_ready(web_port: int, url: str):
    def wait_and_open():
        for _ in range(120):
            if port_in_use(web_port):
                webbrowser.open(url)
                return
            time.sleep(0.5)

    threading.Thread(target=wait_and_open, daemon=True).start()


def current_port(device: str) -> str:
    """The port to (re)open: the one found at startup, or, if a USB reset brought the
    adapter back under another name, the most likely radio now plugged in."""
    if os.environ.get("YFS_SERIAL_PORT"):
        return device
    present = [port.device for port in serial.tools.list_ports.comports()]
    if device in present:
        return device
    ports = candidate_ports()
    return ports[0].device if ports else device


def use_serial_port(device: str | None):
    """main.py opens a hard-coded Linux port, so redirect it to the one we found (or to nothing, for demo mode)."""
    import asyncio

    import serial_asyncio

    open_serial = serial_asyncio.create_serial_connection

    async def create_serial_connection(loop, protocol_factory, _url, *args, **kwargs):
        if device:
            return await open_serial(loop, protocol_factory, current_port(device), *args, **kwargs)

        class IdleTransport(asyncio.Transport):
            def close(self):
                pass

        return IdleTransport(), protocol_factory()

    serial_asyncio.create_serial_connection = create_serial_connection


def git_summary() -> str | None:
    try:
        run = lambda *args: subprocess.run(
            ["git", "-C", str(DASHBOARD_DIR), *args], capture_output=True, text=True, check=True
        ).stdout.strip()
        return f"Branch '{run('rev-parse', '--abbrev-ref', 'HEAD')}' - {run('log', '-1', '--format=%h %s')}"
    except (OSError, subprocess.CalledProcessError):
        return None


def main():
    print("YFS Dashboard")
    print("-------------")
    if summary := git_summary():
        print(summary)

    web_port = int(os.environ.get("YFS_PORT", "8000"))
    if port_in_use(web_port):
        print(f"The dashboard is already running on port {web_port} - opening it.")
        webbrowser.open(f"http://localhost:{web_port}/")
        return

    cache = cache_dir()
    build_frontend(cache)

    # main.py serves "frontend/dist" relative to the working directory (and checks it on import), so work from the
    # cache, where the build is.
    os.chdir(cache)
    sys.path.insert(0, str(DASHBOARD_DIR))
    device = find_radio()
    url = f"http://localhost:{web_port}/"
    if not device:
        print("No USB radio found - starting in DEMO mode (fake data).")
        print("   Plug in the telemetry radio and relaunch for live data.")
        url += "?demo"

    log_dir = os.environ.setdefault("DASHBOARD_LOG_DIR", str(Path.home() / "Documents" / "YFS Dashboard Logs"))
    use_serial_port(device)

    import uvicorn

    import main as dashboard

    print(f"\nDashboard at {url}")
    print(f"Logging to {log_dir}")
    print("Close this window (or press Ctrl+C) to stop.\n")
    open_browser_when_ready(web_port, url)
    uvicorn.run(dashboard.app, host="127.0.0.1", port=web_port)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
