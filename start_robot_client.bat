@echo off
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  echo Run setup_once.bat once first.
  pause
  exit /b 1
)
if not exist "config\ur3e_real.yaml" (
  echo Run setup_once.bat to create robot config.
  pause
  exit /b 1
)
echo RTDE READ-ONLY monitor. This V6 build has no gripper/Tool I/O driver and sends no chess motion tasks. ARM only opens the Control channel after motion-safety gates and server handshake.
".venv\Scripts\python.exe" -m robot_controller.robot_client --config config\ur3e_real.yaml --env-file robot_controller\.env.robot
pause
