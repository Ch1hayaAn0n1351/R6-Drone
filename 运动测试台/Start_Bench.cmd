@echo off
powershell.exe -NoProfile -ExecutionPolicy Bypass -STA -File "%~dp0motor_bench.ps1"
pause
