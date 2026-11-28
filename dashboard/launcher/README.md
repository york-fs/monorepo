# Dashboard launcher

Double-click to start the telemetry dashboard:

- **Mac:** `Launch Dashboard (Mac).command`
- **Windows:** `Launch Dashboard (Windows).bat`

It finds the telemetry radio, starts the dashboard and opens it in your browser. Close the window that opens to stop
the dashboard.

## What it does

1. **Builds the frontend** in a per-user cache folder, only when the source has changed. Nothing is written into the
   repo. The cache is `~/Library/Caches/yfs-dashboard` on Mac and `%LOCALAPPDATA%\yfs-dashboard` on Windows.
2. **Finds the radio.** It listens on each USB-serial port for a valid telemetry frame and ignores ST-Link
   programmers. If no port is sending data yet (for example, the car is off), it picks the most likely USB-serial
   adapter, and data appears once the car is powered.
3. **Starts the server** on http://localhost:8000 and opens it in the browser. With no radio plugged in, it opens demo
   mode (`/?demo`) instead.

Event logs and recordings go to `Documents/YFS Dashboard Logs`.

## One-time setup

| Tool | Mac | Windows |
|------|-----|---------|
| [uv](https://docs.astral.sh/uv/) | `brew install uv` | `powershell -ExecutionPolicy ByPass -c "irm https://astral.sh/uv/install.ps1 \| iex"` |
| [Node.js](https://nodejs.org) (LTS) | `brew install node` | installer from nodejs.org |
| pnpm | `brew install pnpm` | `npm install -g pnpm` |

uv downloads the right Python version by itself. The first launch takes a minute or two while packages are installed
and the frontend is built. Later launches are quick.

Windows needs the driver for the radio's USB-serial chip. It is usually installed automatically, but if the radio
doesn't show up in Device Manager under *Ports (COM & LPT)*, install the FTDI, CP210x or CH340 driver for the adapter.

If macOS refuses to open the `.command` file, right-click it, choose **Open**, then confirm.

## Options

Set these environment variables to override the defaults:

- `YFS_SERIAL_PORT`: the serial port to use, which skips the search (for example `COM5` or `/dev/cu.usbserial-1234`)
- `YFS_PORT`: the web server port (default `8000`)
- `DASHBOARD_LOG_DIR`: where logs and recordings are saved
