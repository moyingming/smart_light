@echo off
setlocal

rem ============================================================
rem  ESP32-S3 Hand Tuner launcher
rem  Usage:
rem    double-click            -> COM21
rem    start_tuner.bat COM5   -> specify port
rem ============================================================

set "PY=C:\Espressif\tools\python\v6.1\venv\Scripts\python.exe"
set "SCRIPT=%~dp0hand_tuner.py"
set "PORT=%~1"
if "%PORT%"=="" set "PORT=COM21"

if not exist "%PY%" (
    echo [ERROR] Python not found: %PY%
    echo Edit this file and set PY to your python.exe path.
    pause
    exit /b 1
)

if not exist "%SCRIPT%" (
    echo [ERROR] hand_tuner.py not found: %SCRIPT%
    echo Keep this .bat in the same folder as hand_tuner.py.
    pause
    exit /b 1
)

echo ============================================================
echo  ESP32-S3 Hand Tuner
echo  Port: %PORT%   Baud: 921600
echo  Close this window to exit.
echo ============================================================
echo.

"%PY%" "%SCRIPT%" --port %PORT%
set "RC=%ERRORLEVEL%"

if not "%RC%"=="0" (
    echo.
    echo [exit code %RC%]
    echo Common causes:
    echo   1. Serial port busy: close other monitor / tuner windows.
    echo   2. Wrong port: check Device Manager for the COM number.
    echo   3. pyserial missing: "%PY%" -m pip install pyserial
    echo.
    pause
)

endlocal
