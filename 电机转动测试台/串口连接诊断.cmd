@echo off
rem Read-only connection diagnosis: only S and ? are allowed.
setlocal
cd /d "%~dp0"
if not exist "%~dp0tools\motor_bench.ps1" (
    echo [R6 Motor Bench] Extract the entire ZIP before starting.
    pause
    exit /b 1
)
"%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoLogo -NoProfile -ExecutionPolicy Bypass -STA -File "%~dp0tools\motor_bench.ps1" -ReadOnly
set "benchExit=%errorlevel%"
if not "%benchExit%"=="0" (
    echo [R6 Motor Bench] Failed. Please send the error text above.
    pause
)
exit /b %benchExit%
