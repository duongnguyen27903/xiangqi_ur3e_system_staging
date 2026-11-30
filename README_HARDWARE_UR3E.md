# UR3e Hardware Integration – V6 Motion-only

## Current scope

The current V6 has been simplified as requested:

- HITBOT Z-EFG-R driver `robot_controller/z_efg_r.py` removed.
- No `RTDEIOInterface` import, connection or Tool DO writes.
- No gripper open/close/safe-idle code.
- No RNM/RNK, pinout, active-low, pulse count, 24V, common-ground or capture-bin configuration checks.
- RTDE Receive remains read-only at startup.
- RTDE Control can only be opened after the server ARM handshake and the remaining motion-safety gates.
- Hardware chess Pick & Place is explicitly disabled. The server hard-locks `pick_place=false` in this build and never dispatches a physical chess task, even if a stale/incorrect client claims `pick_place=true`.

The physical HITBOT gripper and camera mount may remain attached, but V6 does not control the gripper. Because of that, this version cannot physically pick, move or release chess pieces. Simulation continues to simulate the full chess game independently.

## Motion readiness gates retained

The robot is not READY for motion until all of these have been verified:

1. Correct PolyScope control mode and Remote/External Control setup.
2. `safety.enable_motion: true` and `UR3E_ENABLE_MOTION=YES`.
3. `UR3E_CELL_SAFETY_CHECKED=YES` and `UR3E_RISK_ASSESSMENT_DONE=YES`.
4. TCP definition and total payload/CoG for the complete tool assembly verified on the pendant.
5. Collision review completed for the robot path and complete assembly, including the HITBOT body/fingers, yellow camera bracket and cables: `safety.collision_review_verified: true` and `UR3E_COLLISION_REVIEW_DONE=YES`.
6. Robot safety mode NORMAL and `UR3E_CONFIRM_IP` matches the actual controller IP.
7. Measured board geometry P00/P08/P90, measured approach/lift clearance and measured Base-frame workspace AABB.

Removing the gripper driver does not remove the need to account for the physical tool geometry, total weight, cable routing or collision envelope. It only removes electrical actuation of the end-effector.

## Readiness capabilities

The client explicitly reports:

- `rtde_motion_control=true` (subject to readiness gates)
- `gripper_control=false`
- `pick_place=false`

A READY status in this build means motion-channel readiness only. It does not mean physical chess play is enabled. The server also enforces `HARDWARE_PICK_PLACE_ENABLED = false` independently of the client capability report. The Game Manager blocks robot turns in Hardware mode with `WAITING_FOR_PICK_PLACE_CAPABILITY` and does not send `ROBOT_EXECUTE_MOVE`.

## Side assignment: human Red, robot Black

The default Game Manager settings are:

```text
humanSide = r
robotSide = b
firstTurn = r
```

The human moves Red pieces. Camera 1 infers human moves using `humanSide` only. The Game Manager selects robot moves using `robotSide` only. Before creating a task it verifies:

- source piece belongs to `robotSide`;
- `side == robotSide`;
- captured piece, if any, belongs to `humanSide`.

Thus the robot must never move a Red source piece when the human is Red.

**Capture distinction:** when Black captures a Red piece, that Red piece occupies the destination square and must be removed before Black can occupy that square. The previous hardware code did this by picking the captured Red piece first and moving it to a capture tray, then moving the Black piece. That physical captured-piece removal has been removed with the gripper driver. In this motion-only version no hardware capture or Pick & Place task is sent.

## What is deliberately unavailable

- Physical gripper open/close.
- Tool DO0/DO1 actuation.
- RNM/RNK protocol handling.
- Automatic captured-piece removal and capture-bin routing.
- Physical hardware chess turns / Pick & Place.

These functions must only be reintroduced as a separately commissioned driver after the actual cable variant, manufacturer wiring, electrical interface, power supply and safe gripping parameters are verified. Do not bypass the current gates or restore Tool I/O commands by editing environment flags.

## Current calibration commands

Read-only capture / validation tools remain available:

```powershell
python -m robot_controller.calibrate_board --ip 192.168.1.10 --config config/ur3e_real.yaml
python -m robot_controller.validate_board_geometry --ip 192.168.1.10 --config config/ur3e_real.yaml --cells "4,4;9,8" --max-error-mm 8
python -m camera2.capture_handeye_sample --ip 192.168.1.10 --square-size-m <MEASURED_METRES> --pattern-cols 7 --pattern-rows 5 --samples camera2/calibration/handeye_samples.json
python -m camera2.handeye_calibration --samples camera2/calibration/handeye_samples.json --output config/handeye_calibration_d455f.json --method TSAI
python -m camera2.validate_handeye --samples camera2/calibration/handeye_samples.json --handeye config/handeye_calibration_d455f.json
```

Use measured values only. These tools do not jog or move the robot.
