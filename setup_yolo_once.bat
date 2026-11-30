@echo off
setlocal
cd /d "%~dp0"
set "PYTHON=%~dp0.venv\Scripts\python.exe"
if not exist "%PYTHON%" (
  echo Missing .venv. Run setup_once.bat first.
  pause
  exit /b 1
)
"%PYTHON%" -c "import ultralytics,sys; print('Ultralytics', ultralytics.__version__); sys.exit(0 if ultralytics.__version__ == '8.4.174' else 1)" >nul 2>&1
if not errorlevel 1 (
  echo Required Ultralytics 8.4.174 is already installed. No install needed.
  goto VERIFY
)
echo Installing/updating the pinned YOLO runtime (Ultralytics 8.4.174)...
"%PYTHON%" -m pip install -r requirements-camera2-yolo.txt
if errorlevel 1 (
  echo YOLO installation failed. Check Internet/PyTorch wheel compatibility.
  pause
  exit /b 1
)
:VERIFY
"%PYTHON%" -c "from ultralytics import YOLO; print('Ultralytics YOLO import OK')"
if errorlevel 1 (
  echo YOLO import failed.
  pause
  exit /b 1
)
echo.
echo YOLO runtime is ready. Put your weights at:
echo models\camera2\xiangqi_piece_yolo.pt
echo Then run start_camera2_yolo.bat or start_all.bat.
echo.
pause
endlocal
