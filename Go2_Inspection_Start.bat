@echo off
chcp 65001 >nul
title Go2 EDU - Industrial Inspection System (Product V3)
cd /d "%~dp0"

echo ==============================================================
echo   Unitree Go2 EDU - Autonomous Industrial Inspection (V3)
echo   Starting local server and opening Mission Control UI...
echo ==============================================================
echo.

where python >nul 2>&1
if errorlevel 1 (
    echo [ERROR] Python 3.12 not found in PATH.
    pause
    exit /b 1
)

python launcher.py %*
if errorlevel 1 (
    echo.
    echo [ERROR] Server exited with an error.
    pause
    exit /b 1
)
