@echo off
cd /d "%~dp0"
powershell.exe -ExecutionPolicy Bypass -NoProfile -File "%~dp0sendcmd.ps1" %*
echo.
echo [sendcmd.bat] done. Press any key to close this window.
pause >nul
