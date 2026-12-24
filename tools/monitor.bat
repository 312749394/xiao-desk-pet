@echo off
cd /d "%~dp0"
powershell.exe -ExecutionPolicy Bypass -NoProfile -File "%~dp0monitor.ps1" %*
echo.
echo [monitor.bat] process exited. Press any key to close this window.
pause >nul
