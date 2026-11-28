@echo off
rem Double-click to find the telemetry radio and open the dashboard in the browser.
rem Needs uv, Node.js and pnpm. See README.md in this folder.
title YFS Dashboard
cd /d "%~dp0"

rem Keep the Python environment out of the repo (and out of OneDrive).
set "UV_PROJECT_ENVIRONMENT=%LOCALAPPDATA%\yfs-dashboard\venv"
set "UV_LINK_MODE=copy"
set "PYTHONDONTWRITEBYTECODE=1"
set "PYTHONUTF8=1"
set "PYTHONUNBUFFERED=1"
set "PATH=%USERPROFILE%\.local\bin;%PATH%"

where uv >nul 2>nul
if errorlevel 1 (
    echo [X] uv is not installed. Install it by running this in PowerShell, then relaunch:
    echo     powershell -ExecutionPolicy ByPass -c "irm https://astral.sh/uv/install.ps1 | iex"
    echo.
    pause
    exit /b 1
)

uv run --project .. --frozen --quiet python launch.py
echo.
pause
