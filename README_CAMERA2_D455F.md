# Camera 2 – Intel RealSense D455f on USB 2.x

This add-on is separate from the stable Camera 1 / `app.py`, Game Manager, dashboard and UR3e RTDE controller. It does not issue robot motion, gripper I/O or ARM commands.

## 1. Confirmed device from this workstation

- Intel RealSense D455f
- Serial: `309622301084`
- Product ID: `0B5C`
- Firmware: `5.17.3.10`
- Windows/librealsense reports USB type: `2.1`
- Previous stream profile: 640x480 RGB + depth at 30 FPS
- Observed center depth: about 0.361 m, with holes/noise in the displayed depth map

The project now deliberately accepts USB 2.x. It does not require the user to find a USB 3.x port.

## 2. USB 2.x stream profile

The checked-in `config/camera2_d455f.yaml` uses:

- Depth: 640x480 @ 15 FPS
- RGB: 640x480 @ 15 FPS
- RGB and depth at the same frame rate for paired frames and alignment
- Depth range for the project's 640x480 profile: 0.34–2.0 m (configurable)

Intel's D400 Series datasheet lists 640x480 depth/imager at 15 FPS as a simultaneous USB 2.0 configuration. The D455/D455f Minimum-Z entry at 640x480 is 320 mm, not the 520 mm value for 1280x720. The project uses 340 mm as a conservative operational cutoff for this selected profile; validate it using the actual gripper/camera pose and measured targets.

The USB 2.x mode prioritizes stable paired samples and localization quality over maximum frame rate. It is suitable for a stop-and-capture workflow: move the robot to a pre-pick pose, stop, allow the camera/gripper to settle, then capture a short burst.

## 3. Processing algorithms added

1. RealSense spatial edge-preserving filter (magnitude/alpha/delta configurable; hole filling disabled by default to avoid inventing depth across piece edges).
2. Central/inner bounding-box depth ROI, reducing contamination from the board and neighboring objects.
3. Valid-pixel ratio and minimum sample-count checks.
4. Median + MAD robust outlier rejection; reports MAD and standard deviation.
5. Five-frame pixel-wise median after robot motion has stopped. Initial settling frames are discarded; pixels without sufficient valid-frame support remain invalid (zero). This avoids carrying old depth values from before a robot movement.
6. YOLO detection persistence: bounding boxes must be seen consistently in at least two frames before appearing as stable detections.
7. Hough-circle candidate proposals now supplement YOLO in position-first mode. They recover likely round-piece positions but do not identify Red/Black or piece type; yellow `POS?` candidates can be false positives.
8. Geometry-first temporal tracking preserves a piece position even if YOLO class flickers from frame to frame.
9. Camera XYZ and optional Base XYZ estimates are exported for inspection; board-plane fallback remains fail-closed and requires measured hand-eye transform, board plane and piece-top height.

## 4. Install

Use the project's 64-bit Python environment:

```powershell
python -m pip install -r requirements-camera2.txt
```

Optional YOLO preview dependencies (only after trained weights exist):

```powershell
python -m pip install -r requirements-camera2-yolo.txt
```

## 5. Diagnose and view RGB/depth

```powershell
python -m camera2.diagnose
python -m camera2.viewer --config config/camera2_d455f.yaml
```

Viewer keys:

- `q` / `Esc`: quit.
- `s`: save current RGB + aligned depth + metadata.
- `t`: discard settling frames and save a five-frame stable depth median.

No UR3e commands are issued.

## 6. Test classical circular candidates (no trained model required)

```powershell
python -m camera2.piece_candidate_viewer --config config/camera2_d455f.yaml
```

Hough-circle candidates are only visual proposals to help inspect the round-piece geometry and prepare labels. The output is not semantic detection and is not safe for pick commands.

## 7. YOLO preview (requires trained weights)

The uploaded YOLO checkpoint has been placed at `models/camera2/xiangqi_piece_yolo.pt`. It is a YOLO11s DetectionModel checkpoint saved by Ultralytics 8.4.174, with 15 classes: 14 Xiangqi piece classes plus `chessboard`. The adapter maps the 14 piece classes to the existing game codes. Camera 2 now uses position-first/high-recall mode: lower YOLO confidence, augmented inference, a Hough-circle fallback for missed circular pieces, and class-agnostic temporal association. A small box mislabeled as `chessboard` is retained as `unknown_piece`; a large board box is dropped. The checkpoint training metadata records `imgsz=640`.

Install the matching runtime once using `setup_yolo_once.bat`, then preview:

```powershell
python -m camera2.yolo_viewer --config config/camera2_d455f.yaml
```

The checkpoint's exact class order is documented in `camera2/classes_xiangqi.txt`. Do not reorder class IDs: it contains 14 piece classes and one `chessboard` scene class.

For final grasp localization, a top-face segmentation mask or calibrated grasp-point keypoint is better than blindly taking the geometric center of an occluded box.

## 8. Eye-in-Hand / hand-eye calibration

Use a rigid printed checkerboard or ChArUco target fixed to the work surface. Keep the active TCP unchanged. Move the arm manually with the teach pendant; `capture_handeye_sample.py` only reads `actual_TCP_pose` via RTDE and captures camera images.

```powershell
python -m camera2.capture_handeye_sample --ip 192.168.1.10 --square-size-m 0.020 --pattern-cols 7 --pattern-rows 5 --samples camera2/calibration/handeye_samples.json
python -m camera2.handeye_calibration --samples camera2/calibration/handeye_samples.json --output config/handeye_calibration_d455f.json --method TSAI
```

The `0.020` square size is an example only. Replace it with the measured target square size. Capture at least 12 varied robot orientations and positions. Validate the resulting transform against independent measured points before any robot use.

## 9. Important limitations and safety boundary

- A D455f is a long-range stereo camera. Depth quality must be measured at the actual pre-pick distance; a valid single pixel or center-depth reading is not a quality certificate.
- If the target is below the selected profile's reliable range or the ROI validity/spread checks fail, the code rejects RGB-D localization. It may use the measured board-plane fallback only after all required calibration data is present.
- Hough-circle candidate proposals are not a piece classifier.
- The supplied YOLO11s checkpoint is included. It still needs validation on the actual mounted-camera view; retraining/fine-tuning may be needed if missed-piece rate remains high.
- No Camera 2 function in this add-on sends UR3e motion or gripper commands. Do not connect localization output to RTDE motion until hand-eye calibration, board-plane calibration, grasp geometry, workspace, collision clearance and independent physical validation are complete.
- The current high-recall mode intentionally trades precision for position coverage. Circle-only proposals and low-confidence YOLO boxes must be treated as candidates, not confirmed grasp targets. Use the Camera 1 source square / move plan to select the intended piece; do not pick by class label alone.
- `board_target_matcher.py` associates a localized Base-frame candidate with a source `(row, col)` from Camera 1 using the measured `BoardGeometry` pitches. It rejects candidates outside the measured cell tolerance and ambiguous nearest candidates.


## 10. Position-first target matching

- `position_first_detector.py` merges YOLO boxes at confidence 0.12 with circular Hough proposals. Circle-only candidates are labeled `POS?` and remain unclassified.
- `pick_target_localizer.py` samples aligned Depth and returns Camera XYZ. It returns Base XYZ only with a valid `T_tool_camera` file and a stable RTDE TCP pose.
- `server_move_observer.py` attaches as an additional dashboard observer, receives `ROBOT_TASK_STARTED` events and sends no game/robot commands.
- `board_target_matcher.py` compares localized Base XYZ with the announced source/destination `(row,col)` using calibrated `BoardGeometry`; it rejects candidates outside measured cell pitch tolerance or ambiguous nearest matches.
- The current project readiness log reports missing P00/P08/P90 calibration and `calibration_loaded=false`. Automatic cell matching and Base XYZ will remain disabled until board calibration and hand-eye calibration are completed.
- The viewer never uses a detection to trigger RTDE motion or gripper I/O. It only previews and saves candidates to `camera2/captures/pick_targets_*.json`.

## Position-first localization (V6 current)

The active configuration uses high-recall YOLO + Hough-circle proposals. Class labels are advisory; the system prioritizes candidate position. The viewer displays short candidate IDs to avoid the text overlap seen when more than 30 candidates are present. Click a candidate for its detailed Depth/XYZ line. Press `T` only after the camera/robot has stopped to capture a five-frame depth median for the selected candidate; press `S` to save all candidates.

For Base XYZ and source-cell association, complete [`HUONG_DAN_CALIBRATION_TIEP_THEO_V6.md`](HUONG_DAN_CALIBRATION_TIEP_THEO_V6.md): Board Geometry P00/P08/P90 and eye-in-hand Hand-Eye calibration. `No ROBOT_TASK_STARTED event` is expected until the Game Manager actually emits a robot move task.
