@echo off
setlocal
cd /d "%~dp0"
set "ROOT=%~dp0"
set "PYTHON=%~dp0.venv\Scripts\python.exe"

echo ============================================================
echo XIANGQI UR3e V6 - START ALL
echo ============================================================

if not exist "%PYTHON%" (
  echo Missing .venv. Run setup_once.bat once first.
  pause
  exit /b 1
)
if not exist "%~dp0node_modules\express\package.json" (
  echo Missing node_modules. Run setup_once.bat once first.
  pause
  exit /b 1
)
if not exist "%~dp0core\chessboard_detector.py" (
  echo Missing core\chessboard_detector.py. Run setup_once.bat and choose your old project folder.
  pause
  exit /b 1
)
if not exist "%~dp0onnx\pose\4_v6-0301.onnx" (
  echo Missing pose ONNX model. Run setup_once.bat and choose your old project folder.
  pause
  exit /b 1
)
if not exist "%~dp0onnx\layout_recognition\nano_v3-0319.onnx" (
  echo Missing classifier ONNX model. Run setup_once.bat and choose your old project folder.
  pause
  exit /b 1
)

if not exist "%~dp0.env" copy "%~dp0.env.example" "%~dp0.env" >nul
if not exist "%~dp0config\ur3e_real.yaml" copy "%~dp0config\ur3e_real.example.yaml" "%~dp0config\ur3e_real.yaml" >nul
if not exist "%~dp0robot_controller\.env.robot" copy "%~dp0robot_controller\.env.robot.example" "%~dp0robot_controller\.env.robot" >nul

echo Starting Node.js Game Server...
start "Xiangqi Server" "%~dp0start_server.bat"
timeout /t 2 /nobreak >nul

echo Starting Camera 1 - iVCam / ONNX...
start "Camera 1 - iVCam" "%~dp0start_vision.bat"

echo Starting Camera 2 - Intel RealSense D455f...
start "Camera 2 - D455f" "%~dp0start_camera2_viewer.bat"

echo.
echo Dashboard: http://localhost:3000
echo Camera 1 Gradio: http://localhost:7860
echo Camera 2 viewer: separate OpenCV windows
echo Choose e2eSoft iVCam in the Camera 1 browser panel.

echo.
choice /C YN /N /M "Start UR3e RTDE client in READ-ONLY monitoring mode? [Y/N] "
if errorlevel 2 goto SKIP_ROBOT
start "UR3e RTDE - READ ONLY" "%~dp0start_robot_client.bat"
:SKIP_ROBOT

start "" "http://localhost:3000"
start "" "http://localhost:7860"
echo.
echo All selected services have been started.
echo To stop: close each component terminal window. Physical robot motion remains interlocked.
echo.
pause
endlocal
