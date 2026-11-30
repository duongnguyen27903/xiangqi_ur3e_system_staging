# Camera 2 – Pick Target Localizer

`position_first_detector.py` merges two independent proposal sources:

- YOLO11s at low confidence (`0.12`) with `augment=True` for higher recall.
- Hough-circle proposals to add likely round pieces missed by YOLO.

The temporal stabilizer associates boxes by geometry, not class identity, so a class flicker does not lose the piece position. `unknown_piece` and `circle_fallback` candidates are explicitly unclassified.

`pick_target_localizer.py` accepts any detection and aligned D455f frame. It produces Camera XYZ from a valid Depth ROI. It only produces Base XYZ when both of these are present:

1. `config/handeye_calibration_d455f.json`, produced by the hand-eye calibration procedure, containing a validated `T_tool_camera` matrix.
2. A stable, read-only `actual_TCP_pose` sampled around the camera frame.

It may use a measured board-top plane fallback only when the plane point, plane normal and piece top height have all been measured and configured. It never guesses those values.

Run `start_camera2_yolo.bat`. The viewer tries to read `UR3E_IP` from `robot_controller/.env.robot` but uses only `RTDEReceiveInterface`. Click a target candidate and press `S`; JSON goes to `camera2/captures/`.

Green = YOLO box. Yellow `POS?` = circle-only proposal. Low confidence and circle candidates improve position coverage but are not a safe motion trigger. The user must choose the intended source square from the game move and validate the candidate. This module does not connect to RTDE Control or the gripper.


## Server move and source-cell matching

The viewer can observe the existing Xiangqi server's `ROBOT_TASK_STARTED` broadcast as an additional `dashboard` WebSocket client. It only sends `HELLO`; it does not send any move, ARM, DISARM, stop or robot-control message.

If `config/ur3e_real.yaml` contains valid measured P00/P08/P90 calibration, `BoardGeometry` maps the announced source cell into Base coordinates. `board_target_matcher.py` then selects the nearest candidate that has valid Base XYZ, with a tolerance derived from measured grid pitch. Class labels are not used as the deciding feature.

The supplied readiness log still shows invalid/empty board calibration and `calibration_loaded=false`; so Base XYZ and automatic source-cell association are expected to remain unavailable until the physical calibration steps are complete.
