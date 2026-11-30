"""D455f RGB intrinsic calibration with a ChArUco target; read-only, no robot motion."""
from __future__ import annotations
import argparse, json
from pathlib import Path
from datetime import datetime, timezone
import cv2
import numpy as np
import yaml
from camera2.realsense_d455f import RealSenseD455f


def make_board(aruco, sx, sy, square_m, marker_m):
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_5X5_100)
    if hasattr(aruco, "CharucoBoard"):
        try:
            board = aruco.CharucoBoard((sx, sy), square_m, marker_m, dictionary)
        except Exception:
            board = aruco.CharucoBoard_create(sx, sy, square_m, marker_m, dictionary)
    else:
        board = aruco.CharucoBoard_create(sx, sy, square_m, marker_m, dictionary)
    return dictionary, board


def detect(image, aruco, dictionary, board):
    """Return ChArUco corners/IDs and marker corners/IDs across OpenCV APIs."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    params = aruco.DetectorParameters()

    # OpenCV builds with the newer API (e.g. 4.13) expose CharucoDetector and
    # may no longer expose interpolateCornersCharuco.
    if hasattr(aruco, "CharucoDetector"):
        detector = aruco.CharucoDetector(board)
        result = detector.detectBoard(gray)
        if len(result) == 4:
            cc, ci, mc, mi = result
        else:  # defensive compatibility with alternate bindings
            cc, ci = result[:2]
            mc = mi = None
    else:
        if hasattr(aruco, "ArucoDetector"):
            mc, mi, _ = aruco.ArucoDetector(dictionary, params).detectMarkers(gray)
        else:
            mc, mi, _ = aruco.detectMarkers(gray, dictionary, parameters=params)
        if mi is None or len(mi) < 4:
            return None, None, mc, mi
        if not hasattr(aruco, "interpolateCornersCharuco"):
            raise RuntimeError(
                "This OpenCV build has neither CharucoDetector nor "
                "interpolateCornersCharuco. Install opencv-contrib-python."
            )
        count, cc, ci = aruco.interpolateCornersCharuco(mc, mi, gray, board)
        if cc is None or ci is None or int(count) < 6:
            return None, None, mc, mi

    if cc is None or ci is None or len(ci) < 6:
        return None, None, mc, mi
    return cc, ci, mc, mi


def calibrate_charuco_compat(aruco, board, all_c, all_i, size):
    """Use legacy Charuco calibration where present, otherwise board point matching."""
    if hasattr(aruco, "calibrateCameraCharuco"):
        return aruco.calibrateCameraCharuco(all_c, all_i, board, size, None, None)

    object_points, image_points = [], []
    for corners, ids in zip(all_c, all_i):
        obj, img = board.matchImagePoints(corners, ids)
        if obj is None or img is None or len(obj) < 6:
            continue
        object_points.append(np.asarray(obj, dtype=np.float32).reshape(-1, 1, 3))
        image_points.append(np.asarray(img, dtype=np.float32).reshape(-1, 1, 2))
    if len(object_points) < 3:
        raise SystemExit("Not enough ChArUco correspondences for calibration.")
    return cv2.calibrateCamera(object_points, image_points, size, None, None)


def capture(a):
    if not hasattr(cv2, "aruco"):
        raise SystemExit("cv2.aruco missing. Install opencv-contrib-python.")
    cfg = yaml.safe_load(Path(a.camera_config).read_text(encoding="utf-8")) or {}
    cam_cfg = dict(cfg.get("camera", {}))
    cam_cfg["spatial_filter"] = cfg.get("depth", {}).get("spatial_filter", {})
    cam = RealSenseD455f(cam_cfg)
    aruco = cv2.aruco
    dictionary, board = make_board(aruco, a.squares_x, a.squares_y, a.square_length_m, a.marker_length_m)
    out = Path(a.samples); out.parent.mkdir(parents=True, exist_ok=True)
    records = [] if a.overwrite or not out.exists() else json.loads(out.read_text(encoding="utf-8"))
    try:
        print("Read-only capture. Move camera/board manually; collect varied tilts and image positions.")
        print(f"Board {a.squares_x}x{a.squares_y} squares, square {a.square_length_m*1000:.1f}mm, "
              f"marker {a.marker_length_m*1000:.1f}mm, DICT_5X5_100")
        print(f"OpenCV: {cv2.__version__}; ChArUco API: " +
              ("CharucoDetector" if hasattr(aruco, "CharucoDetector") else "legacy interpolateCornersCharuco"))
        print("Press S to save valid view; Q to quit.")
        print("Camera:", cam.start())
        while True:
            frame = cam.get_frame()
            image = frame.color_bgr
            cc, ci, mc, mi = detect(image, aruco, dictionary, board)
            preview = image.copy()
            if mi is not None and mc is not None:
                aruco.drawDetectedMarkers(preview, mc, mi)
            valid = cc is not None
            if valid:
                if cc is not None and ci is not None:
                    cc = np.asarray(cc)
                    ci = np.asarray(ci)

                    if cc.size > 0 and ci.size > 0:
                        cc = cc.reshape(-1, 1, 2).astype(np.float32)
                        ci = ci.reshape(-1, 1).astype(np.int32)

                        if len(cc) == len(ci):
                            aruco.drawDetectedCornersCharuco(preview, cc, ci)
            msg = f"CHARUCO OK: {len(ci)} corners | S save" if valid else "Board not detected sufficiently"
            cv2.putText(preview, msg, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, .55,
                        (0,255,0) if valid else (0,0,255), 2)
            cv2.putText(preview, f"Saved views: {len(records)} (recommended >= 20)", (10,50),
                        cv2.FONT_HERSHEY_SIMPLEX, .52, (255,255,0), 2)
            cv2.imshow("D455f ChArUco RGB Intrinsic Calibration", preview)
            key = cv2.waitKey(1) & 0xff
            if key in (ord("q"), 27): break
            if key == ord("s") and valid:
                center = np.mean(cc.reshape(-1,2), axis=0).tolist()
                if records:
                    centers = np.asarray([r["image_center_px"] for r in records], dtype=float)
                    if np.min(np.linalg.norm(centers-np.asarray(center), axis=1)) < a.min_center_shift_px:
                        print("Rejected near-duplicate view; tilt/move board to another image region."); continue
                records.append({
                    "image_size":[int(image.shape[1]),int(image.shape[0])],
                    "charuco_corners":cc.reshape(-1,2).astype(float).tolist(),
                    "charuco_ids":ci.reshape(-1).astype(int).tolist(),
                    "image_center_px":center,"corner_count":int(len(ci)),
                    "frame_number":int(frame.frame_number),
                    "captured_utc":datetime.now(timezone.utc).isoformat()
                })
                out.write_text(json.dumps(records,indent=2),encoding="utf-8")
                print(f"Saved view {len(records)} with {len(ci)} corners: {out}")
    finally:
        cam.close(); cv2.destroyAllWindows()


def calibrate(a):
    if not hasattr(cv2, "aruco"): raise SystemExit("cv2.aruco missing; install opencv-contrib-python.")
    records=json.loads(Path(a.samples).read_text(encoding="utf-8"))
    if len(records)<a.min_views: raise SystemExit(f"Need >= {a.min_views} views; found {len(records)}.")
    aruco=cv2.aruco
    _,board=make_board(aruco,a.squares_x,a.squares_y,a.square_length_m,a.marker_length_m)
    size=tuple(records[0]["image_size"]); all_c=[]; all_i=[]
    for n,r in enumerate(records):
        if tuple(r["image_size"])!=size: raise SystemExit(f"Resolution mismatch in sample {n}.")
        c=np.asarray(r["charuco_corners"],np.float32).reshape(-1,1,2)
        ids=np.asarray(r["charuco_ids"],np.int32).reshape(-1,1)
        if len(ids)>=6: all_c.append(c); all_i.append(ids)
    if len(all_c)<a.min_views: raise SystemExit("Not enough usable views.")
    result=calibrate_charuco_compat(aruco,board,all_c,all_i,size)
    rms,K,D=result[:3]
    if not np.isfinite(rms) or not np.isfinite(K).all() or not np.isfinite(D).all():
        raise SystemExit("Calibration returned invalid numeric values.")
    payload={
      "camera_model":"Intel RealSense D455f RGB",
      "resolution":{"width":int(size[0]),"height":int(size[1])},
      "board":{"type":"ChArUco","squares_x":a.squares_x,"squares_y":a.squares_y,
               "square_length_m":a.square_length_m,"marker_length_m":a.marker_length_m,
               "dictionary":"DICT_5X5_100"},
      "camera_matrix":K.astype(float).tolist(),
      "distortion_coefficients":D.reshape(-1).astype(float).tolist(),
      "intrinsics":{"fx":float(K[0,0]),"fy":float(K[1,1]),"cx":float(K[0,2]),"cy":float(K[1,2])},
      "reprojection_rms_px":float(rms),"views_used":len(all_c),"captured_views":len(records),
      "opencv_version":cv2.__version__,
      "calibrated_utc":datetime.now(timezone.utc).isoformat(),
      "note":"RGB intrinsics only; not depth-color extrinsics, hand-eye, board-plane, TCP, or robot Base calibration."
    }
    dest=Path(a.output); dest.parent.mkdir(parents=True,exist_ok=True)
    dest.write_text(json.dumps(payload,indent=2),encoding="utf-8")
    print(json.dumps(payload,indent=2)); print(f"Saved: {dest}")
    if rms>a.max_rms_px:
        print(f"WARNING: RMS {rms:.3f}px > {a.max_rms_px:.2f}px. Recapture with varied sharp views.")
        return 2
    print("RMS gate passed; independently validate with held-out images.")
    return 0


def main():
    p=argparse.ArgumentParser(description="D455f RGB ChArUco intrinsic calibration")
    p.add_argument("--mode",choices=["capture","calibrate"],required=True)
    p.add_argument("--camera-config",default="config/camera2_d455f.yaml")
    p.add_argument("--samples",default="camera2/calibration/charuco_intrinsic_samples.json")
    p.add_argument("--output",default="camera2/calibration/d455f_rgb_intrinsics_640x480.json")
    p.add_argument("--squares-x",type=int,default=7); p.add_argument("--squares-y",type=int,default=5)
    p.add_argument("--square-length-m",type=float,default=0.035)
    p.add_argument("--marker-length-m",type=float,default=0.026)
    p.add_argument("--min-views",type=int,default=15)
    p.add_argument("--min-center-shift-px",type=float,default=12.0)
    p.add_argument("--max-rms-px",type=float,default=0.8)
    p.add_argument("--overwrite",action="store_true")
    a=p.parse_args()
    if a.mode=="capture": capture(a)
    else: raise SystemExit(calibrate(a))


if __name__=="__main__": main()
