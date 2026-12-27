@echo off
rem Windows-side PS5 DualSense HID -> WSL UDP bridge.
rem Run WSL side first: bash scripts/run_ps5_control.sh
setlocal
set "PY=python"
where python >nul 2>nul
if errorlevel 1 (
  where py >nul 2>nul
  if errorlevel 1 (
    echo Python 3 not found. Install Python 3 or run ps5_bridge_windows.py with your Python.
    exit /b 1
  )
  set "PY=py -3"
)
%PY% "%~dp0ps5_bridge_windows.py" %*
