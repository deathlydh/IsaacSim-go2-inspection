@echo off
chcp 65001 >nul
title Go2 EDU - Full 3D Inspection System (Isaac Sim 6.1 + SCADA V3)
cd /d "%~dp0"

echo ==============================================================
echo   Unitree Go2 EDU - Full 3D Autonomous Inspection (V3)
echo   1-Click Launch: NVIDIA Isaac Sim 6.1 + Mission Control UI
echo ==============================================================
echo.

where python >nul 2>&1
if errorlevel 1 (
    echo [ERROR] Python 3.12 not found in PATH.
    pause
    exit /b 1
)

python -c "import socket, sys; s = socket.socket(socket.AF_INET, socket.SOCK_STREAM); s.settimeout(0.35); rc = s.connect_ex(('127.0.0.1', 8227)); s.close(); sys.exit(0 if rc == 0 else 1)"
if errorlevel 1 (
    if exist "%~dp0start_factory_v2.bat" (
        echo [1/2] Starting NVIDIA Isaac Sim 6.1 ^(Factory V2, port 8227^) in a separate window...
        start "NVIDIA Isaac Sim 6.1 - Factory V2" cmd /c "%~dp0start_factory_v2.bat"
    ) else (
        echo [WARN] start_factory_v2.bat not found in %~dp0. Starting Mission Control UI only.
    )
) else (
    echo [1/2] NVIDIA Isaac Sim 6.1 ^(127.0.0.1:8227^) is already running.
)

echo [2/2] Starting Mission Control Backend and opening http://localhost:8000 ...
echo       UI will auto-switch to 3D Isaac Sim as soon as Factory V2 is ready.
echo.

python launcher.py %*
if errorlevel 1 (
    echo.
    echo [ERROR] Server exited with an error.
    pause
    exit /b 1
)
