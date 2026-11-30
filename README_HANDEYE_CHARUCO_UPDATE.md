# Hand-Eye ChArUco update (UR3e + D455F)

This patch replaces only:
- `camera2/capture_handeye_sample.py`
- `camera2/handeye_calibration.py`

It does not change `app.py`, the game logic, YOLO, the web UI, robot motion code, TCP, or payload settings.

## What changed

- Capture now reads the board definition and calibrated RGB `K`/distortion directly from `camera2/calibration/d455f_rgb_intrinsics_640x480.json`.
- Uses the same ChArUco board as intrinsic calibration: 7x5 squares, 35 mm square, 26 mm marker, `DICT_5X5_100` (read from JSON, not hard-coded as an assumption).
- Reads actual TCP pose using `RTDEReceiveInterface.getActualTCPPose()` only.
- Does not issue URScript, MoveJ/MoveL, stop, gripper, or I/O commands.
- Stores each sample with camera frame/timestamp, board definition, detected-corner count and reprojection RMSE.
- Solver uses OpenCV `calibrateHandEye` and retains the fixed-target multi-pose consistency check.

## Before capture

1. Back up the project.
2. Keep the ChArUco board rigidly fixed on the table for the entire session.
3. Keep the camera mount, active TCP and payload/CoG unchanged.
4. Confirm the robot/cell safety checks and use Teach Pendant only to position the arm. Do not use this capture utility to move the robot.
5. Close other applications using the D455F.
6. Verify `UR3E_IP` in `robot_controller/.env.robot` or pass the current robot IP explicitly. Do not assume an old IP.

## Capture

From the project root, with the project's virtual environment active:

```powershell
python -m camera2.capture_handeye_sample --ip 192.168.1.10 --samples camera2/calibration/handeye_samples.json
```

Replace `192.168.1.10` with the currently verified UR3e IP if it differs. The capture program reads the active camera config and intrinsic JSON automatically.

At each pose:
- Jog with Teach Pendant, then wait for the robot to stop and settle.
- Ensure the ChArUco board is sharp and sufficiently visible.
- Press `S` to save; the program rejects weak ChArUco detections or detectable TCP movement during the capture interval.
- Use varied translations and rotations; avoid collecting many nearly identical views.
- Press `Q` to quit.

Collect at least 15-20 well-distributed poses (20-25 is a practical target). More samples do not compensate for poor pose diversity. The solver requires at least 12.

## Solve

```powershell
python -m camera2.handeye_calibration --samples camera2/calibration/handeye_samples.json --output config/handeye_calibration_d455f.json --method TSAI
```

## Validate

```powershell
python -m camera2.validate_handeye --samples camera2/calibration/handeye_samples.json --handeye config/handeye_calibration_d455f.json
```

The consistency check tests whether the fixed board maps to approximately one Base-frame pose across all captures. It is an internal diagnostic, not a metrology certificate. Even if it passes, independently validate the transform with a known physical point and do not enable automatic pick motion solely from this result.

## Important coordinate convention

The output `T_tool_camera` is `^tool T_camera`: it maps a point expressed in the camera frame into the active TCP/tool frame. The downstream Base transform is:

`^base T_camera = ^base T_tool * ^tool T_camera`

The TCP used during capture must be the same active TCP used later for pick planning. If the active TCP changes, this hand-eye result is no longer valid for that TCP.
