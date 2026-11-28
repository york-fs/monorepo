#!/bin/bash
# Double-click to find the telemetry radio and open the dashboard in the browser.
# Needs uv (brew install uv), Node.js and pnpm (brew install node pnpm). See README.md in this folder.

cd "$(dirname "$0")" || exit 1
export PATH="/opt/homebrew/bin:/usr/local/bin:$HOME/.local/bin:$HOME/.cargo/bin:$PATH"

if [[ "$(uname)" == "Darwin" ]]; then
    CACHE="$HOME/Library/Caches/yfs-dashboard"
else
    CACHE="${XDG_CACHE_HOME:-$HOME/.cache}/yfs-dashboard"
fi
# Keep the Python environment out of the repo (and out of OneDrive).
export UV_PROJECT_ENVIRONMENT="$CACHE/venv" UV_LINK_MODE=copy PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1

if command -v uv >/dev/null; then
    uv run --project .. --frozen --quiet python launch.py
    rc=$?
else
    echo "[X] uv is not installed. Install it with:  brew install uv"
    rc=1
fi

echo
read -n1 -r -s -p "Press any key to close this window..."
echo
exit $rc
