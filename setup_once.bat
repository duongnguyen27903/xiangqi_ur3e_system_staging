@echo off
cd /d "%~dp0"
echo ============================================================
echo XIANGQI UR3e V6 - ONE TIME SETUP
echo ============================================================
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0setup_once.ps1"
if errorlevel 1 (
  echo.
  echo Setup failed. Read setup_v6.log and follow HUONG_DAN_CHAY_V6.txt.
  pause
  exit /b 1
)
echo.
echo Setup successful. Next time, double-click start_all.bat only.
pause
