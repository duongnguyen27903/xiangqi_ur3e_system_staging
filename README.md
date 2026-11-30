# Xiangqi UR3e V6 – Position-First Pick Localization

**Windows one-time setup:** `setup_once.bat`  
**Everyday startup:** `start_all.bat`

This V6 preserves Camera 1/iVCam + ONNX, Game Manager, WebSocket, dashboard, robot simulation and the UR3e RTDE monitor. The physical controller has been simplified to motion-channel commissioning only; the HITBOT gripper driver and all Tool I/O control have been removed. Camera 2 uses Intel RealSense D455f over USB 2.1 at 640x480@15 FPS.

## Current Camera 2 capability

- High-recall candidate positions from YOLO11s (low confidence threshold) plus Hough-circle fallback.
- Position tracking across frames independent of predicted class.
- Per-candidate aligned Depth ROI, median/MAD checks and Camera-frame XYZ where depth is valid.
- Click-to-select, `T` for a stationary 5-frame depth median of the selected candidate, and `S` to save candidate JSON.
- Base-frame XYZ only after valid eye-in-hand `T_tool_camera` and stable read-only RTDE TCP pose are available.
- Automatic source-cell association only after P00/P08/P90 Board Geometry calibration and a `ROBOT_TASK_STARTED` game event.

## Calibration instructions

See [`HUONG_DAN_CALIBRATION_TIEP_THEO_V6.md`](HUONG_DAN_CALIBRATION_TIEP_THEO_V6.md) for the exact P00/P08/P90 and Hand-Eye steps. It includes read-only validation tools and commands.

## Hardware controller scope – motion-only

- Default chess roles: Human = Red (`r`), Robot = Black (`b`), Red moves first. `robotSide` is always the opposite of `humanSide`.
- The server validates every human move against `humanSide` and every robot source piece against `robotSide`.
- A captured opponent piece may appear in `capturedPiece`; that is the opponent piece occupying the destination square, not the piece the robot is moving. In a real capture, it must be removed before the robot's own piece can occupy that square.
- This build removes `z_efg_r.py`, RTDE I/O, Tool DO writes and all gripper commands. It reports `gripper_control=false`, `pick_place=false`.
- Simulation still models full moves. Hardware mode is hard-locked against chess Pick & Place with `WAITING_FOR_PICK_PLACE_CAPABILITY`, even if a stale robot client claims to support it; no physical chess task is dispatched.
- RTDE readiness now checks motion-related commissioning only: control mode, motion enable interlocks, cell safety, risk assessment, TCP/payload, collision review, NORMAL safety mode, confirmed IP, board calibration, clearances and workspace.
- The physical gripper and camera bracket remain part of tool payload and collision review even though this software build does not control the gripper.

Camera 2 remains a detector/localizer and observer. It does not issue robot motion, Dashboard commands, Tool DO or gripper commands. Do not enable motion until all remaining cell, TCP/payload, calibration, workspace and collision checks are completed.


## Hardware side ownership and motion-only scope

Default side assignment is human Red (`r`) and robot Black (`b`), with Red moving first. The human move validator accepts only human-side source pieces; the robot move selector and both server/Python guards accept only robot-side source pieces. `capturedPiece` is retained as Xiangqi game metadata and must belong to the human side when the robot captures; it is not the robot source piece.

The previous HITBOT/Tool I/O driver and capture-bin pose recorder are removed. Server policy hard-locks `HARDWARE_PICK_PLACE_ENABLED = false`, so no physical chess task is sent even if a stale robot client advertises `pick_place=true`. Simulation remains full. RTDE Receive and safety-gated Control-channel handshake remain; no gripper or Tool I/O control is present.
