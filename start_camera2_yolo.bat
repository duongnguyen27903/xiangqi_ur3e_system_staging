@echo off
setlocal
cd /d "%~dp0"
set "PYTHON=%~dp0.venv\Scripts\python.exe"
set "WEIGHTS=%~dp0models\camera2\xiangqi_piece_yolo.pt"

if not exist "%PYTHON%" (
  echo Missing .venv. Run setup_once.bat first.
  pause
  exit /b 1
)
if not exist "%WEIGHTS%" (
  echo Model not found: %WEIGHTS%
  pause
  exit /b 1
)
"%PYTHON%" -c "import ultralytics" >nul 2>&1
if errorlevel 1 (
  echo Ultralytics is not installed. Run setup_yolo_once.bat first.
  pause
  exit /b 1
)
"%PYTHON%" -m camera2.yolo_viewer --config config\camera2_d455f.yaml --weights "%WEIGHTS%"
if errorlevel 1 pause
endlocal
