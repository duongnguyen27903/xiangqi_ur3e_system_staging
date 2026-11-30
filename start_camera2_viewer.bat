@echo off
setlocal
cd /d "%~dp0"
set "PYTHON=%~dp0.venv\Scripts\python.exe"
set "WEIGHTS=%~dp0models\camera2\xiangqi_piece_yolo.pt"
set "CONFIG=%~dp0config\camera2_d455f.yaml"

if not exist "%PYTHON%" (
  echo Missing .venv. Run setup_once.bat once first.
  pause
  exit /b 1
)

if exist "%WEIGHTS%" (
  "%PYTHON%" -c "import ultralytics" >nul 2>&1
  if errorlevel 1 (
    echo YOLO weights were found, but Ultralytics is not installed.
    echo Run setup_yolo_once.bat one time, then run start_all.bat again.
    pause
    exit /b 1
  )
  echo Starting Camera 2 with YOLO weights:
  echo %WEIGHTS%
  "%PYTHON%" -m camera2.yolo_viewer --config "%CONFIG%" --weights "%WEIGHTS%"
) else (
  echo YOLO weights not found. Starting RGB-Depth viewer only.
  echo Expected model path:
  echo %WEIGHTS%
  "%PYTHON%" -m camera2.viewer --config "%CONFIG%"
)

if errorlevel 1 pause
endlocal
