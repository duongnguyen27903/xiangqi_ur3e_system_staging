"""Held-out, READ-ONLY live repeatability check for eye-in-hand calibration.

Jog the UR3e only with the Teach Pendant. This program opens RTDEReceive only
and never imports RTDEControl, Dashboard, gripper, socket, or robot I/O APIs.
It captures fresh ChArUco observations and checks whether the fixed board maps
to a consistent pose in the UR Base frame across new robot poses.

This is an independent held-out repeatability check, NOT absolute metrology.
A separately measured Base-frame reference point is still required before
robot motion or pick planning.
"""
from __future__ import annotations
import argparse
import json
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np
import yaml

from camera2.realsense_d455f import RealSenseD455f
from camera2.handeye_calibration import _pose_to_transform, _rotation_angle_rad


def load_intrinsics(path: Path):
    p = json.loads(path.read_text(encoding="utf-8"))
    K = np.asarray(p["camera_matrix"], dtype=np.float64)
    D = np.asarray(p["distortion_coefficients"], dtype=np.float64).reshape(-1, 1)
    if K.shape != (3, 3) or not np.isfinite(K).all() or not np.isfinite(D).all():
        raise ValueError("Intrinsic file has invalid camera_matrix/distortion_coefficients")
    return K, D, p


def make_charuco(aruco, squares_x, squares_y, square_m, marker_m):
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_5X5_100)
    if hasattr(aruco, "CharucoBoard"):
        board = aruco.CharucoBoard((squares_x, squares_y), square_m, marker_m, dictionary)
    else:
        board = aruco.CharucoBoard_create(squares_x, squares_y, square_m, marker_m, dictionary)
    return dictionary, board


def detect_pose(image, aruco, board, K, D, min_corners=12):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    params = aruco.DetectorParameters()
    if hasattr(aruco, "CharucoDetector"):
        detected = aruco.CharucoDetector(board).detectBoard(gray)
        cc, ids = detected[0], detected[1]
        marker_corners = detected[2] if len(detected) > 2 else None
        marker_ids = detected[3] if len(detected) > 3 else None
    else:
        if hasattr(aruco, "ArucoDetector"):
            marker_corners, marker_ids, _ = aruco.ArucoDetector(
                aruco.getPredefinedDictionary(aruco.DICT_5X5_100), params
            ).detectMarkers(gray)
        else:
            marker_corners, marker_ids, _ = aruco.detectMarkers(
                gray, aruco.getPredefinedDictionary(aruco.DICT_5X5_100), parameters=params
            )
        if marker_ids is None or len(marker_ids) < 4:
            return None, None
        count, cc, ids = aruco.interpolateCornersCharuco(marker_corners, marker_ids, gray, board)
        if cc is None or ids is None or int(count) < min_corners:
            return None, None
    if cc is None or ids is None or len(ids) < min_corners:
        return None, None
    obj, img = board.matchImagePoints(cc, ids)
    if obj is None or img is None or len(obj) < min_corners:
        return None, None
    ok, rvec, tvec = cv2.solvePnP(
        np.asarray(obj, dtype=np.float32), np.asarray(img, dtype=np.float32), K, D,
        flags=cv2.SOLVEPNP_ITERATIVE,
    )
    if not ok:
        return None, None
    projected, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    residual = projected.reshape(-1, 2) - np.asarray(img).reshape(-1, 2)
    rmse = float(np.sqrt(np.mean(np.sum(residual * residual, axis=1))))
    if not np.isfinite(rmse) or rmse > 1.5:
        return None, None
    R, _ = cv2.Rodrigues(rvec)
    T_camera_board = np.eye(4, dtype=np.float64)
    T_camera_board[:3, :3] = R
    T_camera_board[:3, 3] = tvec.reshape(3)
    return T_camera_board, {"corner_count": int(len(ids)), "reprojection_rmse_px": rmse}


def evaluate(records, max_rms_mm, max_rotation_rms_deg):
    translations = np.asarray([np.asarray(r["T_base_board"], dtype=float)[:3, 3] for r in records], dtype=float)
    mean_t = translations.mean(axis=0)
    residual_t = np.linalg.norm(translations - mean_t, axis=1)
    rotations = [np.asarray(r["T_base_board"], dtype=float)[:3, :3] for r in records]
    total = np.sum(rotations, axis=0)
    U, _, Vt = np.linalg.svd(total)
    mean_R = U @ Vt
    if np.linalg.det(mean_R) < 0:
        U[:, -1] *= -1
        mean_R = U @ Vt
    residual_r = np.asarray([_rotation_angle_rad(mean_R, R) for R in rotations])
    rms_t = float(np.sqrt(np.mean(residual_t ** 2)) * 1000)
    rms_r = float(np.rad2deg(np.sqrt(np.mean(residual_r ** 2))))
    return {
        "sample_count": len(records),
        "fixed_board_base_translation_mean_m": mean_t.tolist(),
        "translation_rms_mm": rms_t,
        "translation_max_mm": float(residual_t.max()) * 1000,
        "rotation_rms_deg": rms_r,
        "rotation_max_deg": float(np.rad2deg(residual_r.max())),
        "max_translation_rms_mm_gate": float(max_rms_mm),
        "max_rotation_rms_deg_gate": float(max_rotation_rms_deg),
        "held_out_repeatability_pass": bool(rms_t <= max_rms_mm and rms_r <= max_rotation_rms_deg),
        "validation_scope": "Fresh held-out live samples; fixed-board repeatability only, not independent absolute metrology.",
        "robot_commands_sent": False,
    }


def main():
    ap = argparse.ArgumentParser(description="Fresh held-out READ-ONLY Hand-Eye validation")
    ap.add_argument("--ip", default=None)
    ap.add_argument("--robot-config", default="config/ur3e_real.runtime.yaml")
    ap.add_argument("--camera-config", default="config/camera2_d455f.yaml")
    ap.add_argument("--intrinsics", default="camera2/calibration/d455f_rgb_intrinsics_640x480.json")
    ap.add_argument("--handeye", default="config/handeye_calibration_d455f_v2.json")
    ap.add_argument("--output", default="camera2/captures/handeye_live_validation.json")
    ap.add_argument("--squares-x", type=int, default=7)
    ap.add_argument("--squares-y", type=int, default=5)
    ap.add_argument("--square-length-m", type=float, default=0.035)
    ap.add_argument("--marker-length-m", type=float, default=0.026)
    ap.add_argument("--min-corners", type=int, default=12)
    ap.add_argument("--max-rms-mm", type=float, default=5.0)
    ap.add_argument("--max-rotation-rms-deg", type=float, default=2.0)
    args = ap.parse_args()

    if not hasattr(cv2, "aruco"):
        raise SystemExit("Thiếu cv2.aruco; cần opencv-contrib-python.")
    robot_cfg = yaml.safe_load(Path(args.robot_config).read_text(encoding="utf-8")) or {}
    camera_cfg_all = yaml.safe_load(Path(args.camera_config).read_text(encoding="utf-8")) or {}
    camera_cfg = dict(camera_cfg_all.get("camera", {}))
    camera_cfg["spatial_filter"] = camera_cfg_all.get("depth", {}).get("spatial_filter", {})
    ip = args.ip or str(robot_cfg.get("robot", {}).get("ip", "192.168.1.10"))
    K, D, intrinsic_meta = load_intrinsics(Path(args.intrinsics))
    handeye = json.loads(Path(args.handeye).read_text(encoding="utf-8"))
    if handeye.get("transform_name") != "T_tool_camera":
        raise SystemExit("Hand-Eye file must declare transform_name='T_tool_camera'.")
    T_tool_camera = np.asarray(handeye["matrix"], dtype=np.float64)
    if T_tool_camera.shape != (4, 4) or not np.isfinite(T_tool_camera).all():
        raise SystemExit("Invalid Hand-Eye matrix.")

    aruco = cv2.aruco
    dictionary, board = make_charuco(aruco, args.squares_x, args.squares_y,
                                      args.square_length_m, args.marker_length_m)
    cam = RealSenseD455f(camera_cfg)
    receiver = None
    records = []
    try:
        try:
            from rtde_receive import RTDEReceiveInterface
        except Exception as exc:
            raise SystemExit("Không import được ur-rtde; cài requirements-robot.txt.") from exc
        print("READ-ONLY validation: chỉ RTDEReceive + camera; robot không nhận lệnh.")
        print("Robot IP:", ip)
        print("Camera:", cam.start())
        receiver = RTDEReceiveInterface(ip)
        print("Đưa robot bằng Teach Pendant tới các tư thế quan sát khác nhau.")
        print("Giữ nguyên board/camera/TCP. Nhấn S để lưu mẫu, Q để kết thúc.")
        while True:
            frame = cam.get_frame()
            pose_before = [float(x) for x in receiver.getActualTCPPose()]
            T_camera_board, info = detect_pose(frame.color_bgr, aruco, board, K, D, args.min_corners)
            pose_after = [float(x) for x in receiver.getActualTCPPose()]
            preview = frame.color_bgr.copy()
            moving = np.linalg.norm(np.asarray(pose_after[:3]) - np.asarray(pose_before[:3])) > 0.0015 or \
                     np.linalg.norm(np.asarray(pose_after[3:]) - np.asarray(pose_before[3:])) > 0.008
            if T_camera_board is not None and info and not moving:
                status = f"BOARD OK {info['corner_count']} corners RMSE {info['reprojection_rmse_px']:.2f}px | S save"
                color = (0, 220, 0)
            elif moving:
                status, color = "TCP MOVING - wait until fully stopped", (0, 0, 255)
            else:
                status, color = "ChArUco not reliable/in view", (0, 0, 255)
            cv2.putText(preview, status, (8, 25), cv2.FONT_HERSHEY_SIMPLEX, .48, color, 2)
            cv2.putText(preview, f"Fresh validation samples: {len(records)} / 5 minimum", (8, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 0), 2)
            cv2.imshow("UR3e Hand-Eye LIVE VALIDATION (READ ONLY)", preview)
            key = cv2.waitKey(1) & 0xff
            if key in (ord('q'), 27):
                break
            if key == ord('s'):
                if T_camera_board is None or moving:
                    print("Rejected: target invalid or robot not stationary.")
                    continue
                T_base_tool = _pose_to_transform(pose_after)
                T_base_board = T_base_tool @ T_tool_camera @ T_camera_board
                records.append({
                    "captured_utc": datetime.now(timezone.utc).isoformat(),
                    "tcp_pose_m_rad": pose_after,
                    "camera_frame_number": int(frame.frame_number),
                    "charuco": info,
                    "T_base_board": T_base_board.tolist(),
                })
                print(f"Saved held-out sample {len(records)}; board Base XYZ={T_base_board[:3,3].round(5).tolist()} m")
    finally:
        cam.close()
        if receiver is not None:
            try: receiver.disconnect()
            except Exception: pass
        cv2.destroyAllWindows()

    if len(records) < 5:
        print(f"Need at least 5 fresh poses; captured {len(records)}. No PASS/FAIL issued.")
        return 2
    result = evaluate(records, args.max_rms_mm, args.max_rotation_rms_deg)
    payload = {
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "robot_ip": ip,
        "camera_serial": camera_cfg.get("serial"),
        "intrinsics_file": args.intrinsics,
        "intrinsics_reprojection_rms_px": intrinsic_meta.get("reprojection_rms_px"),
        "handeye_file": args.handeye,
        "handeye_method": handeye.get("method"),
        "records": records,
        "evaluation": result,
    }
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(json.dumps(result, indent=2))
    print("Saved:", out)
    if result["held_out_repeatability_pass"]:
        print("PASS: held-out repeatability only. Independent measured Base reference still required; no motion authorized.")
        return 0
    print("FAIL: investigate setup/calibration; do not use for pick planning.")
    return 3

if __name__ == "__main__":
    raise SystemExit(main())
