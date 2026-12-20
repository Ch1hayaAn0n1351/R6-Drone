@echo off
rem R6 Encoder Calibration Bench v1.1.1
rem Target firmware: R6_TM4C_Controller_CCS v1.2.1
setlocal
cd /d "%~dp0"

if not exist "%~dp0tools\motor_bench.ps1" (
    echo [R6 Motor Bench] Extract the entire ZIP before starting.
    pause
    exit /b 1
)

"%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoLogo -NoProfile -ExecutionPolicy Bypass -STA -File "%~dp0tools\motor_bench.ps1"
set "benchExit=%errorlevel%"

if not "%benchExit%"=="0" (
    echo.
    echo [R6 Motor Bench] Failed to start. Please send the error text above.
    pause
)
exit /b %benchExit%
