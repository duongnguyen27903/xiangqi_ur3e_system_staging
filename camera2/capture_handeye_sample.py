"""Read-only Eye-in-Hand capture for a fixed ChArUco board.

Jog the UR3e only with the Teach Pendant. This program reads actual TCP pose
via RTDE and captures RGB from the configured RealSense D455F. It never sends
robot motion, stop, gripper, or I/O commands.
"""
from __future__ import annotations
import argparse, json, os
from pathlib import Path
from datetime import datetime, timezone
import cv2
import numpy as np
import yaml
from camera2.realsense_d455f import RealSenseD455f
from camera2.handeye_calibration import make_charuco_board, detect_charuco_pose


def main():
    p = argparse.ArgumentParser(description="Read-only UR3e + D455F ChArUco hand-eye capture")
    p.add_argument("--ip", default=None, help="UR3e IP; defaults to UR3E_IP or 192.168.1.10")
    p.add_argument("--camera-config", default="config/camera2_d455f.yaml")
    p.add_argument("--intrinsics", default="camera2/calibration/d455f_rgb_intrinsics_640x480.json")
    p.add_argument("--samples", default="camera2/calibration/handeye_samples.json")
    p.add_argument("--min-corners", type=int, default=8)
    p.add_argument("--max-reprojection-rmse", type=float, default=2.0)
    a = p.parse_args()
    if not a.ip:
        try:
            from dotenv import load_dotenv
            load_dotenv("robot_controller/.env.robot", override=False)
        except Exception: pass
    robot_ip = a.ip or os.getenv("UR3E_IP", "192.168.1.10")

    intr_path = Path(a.intrinsics)
    if not intr_path.exists(): raise SystemExit(f"Không tìm thấy intrinsic JSON: {intr_path}")
    intrinsic = json.loads(intr_path.read_text(encoding="utf-8"))
    resolution = intrinsic.get("resolution", {})
    width, height = int(resolution.get("width", 0)), int(resolution.get("height", 0))
    if (width, height) != (640, 480):
        raise SystemExit(f"Intrinsic JSON có resolution {width}x{height}; capture hiện yêu cầu 640x480.")
    board_cfg = intrinsic.get("board", {})
    if board_cfg.get("type") != "ChArUco": raise SystemExit("Intrinsic JSON không khai báo board.type=ChArUco")
    sx, sy = int(board_cfg["squares_x"]), int(board_cfg["squares_y"])
    square_m, marker_m = float(board_cfg["square_length_m"]), float(board_cfg["marker_length_m"])
    dictionary_name = board_cfg.get("dictionary", "DICT_5X5_100")
    K = np.asarray(intrinsic["camera_matrix"], dtype=np.float64)
    D = np.asarray(intrinsic["distortion_coefficients"], dtype=np.float64).reshape(-1, 1)
    if K.shape != (3, 3) or not np.isfinite(K).all() or not np.isfinite(D).all():
        raise SystemExit("Camera matrix/distortion trong intrinsic JSON không hợp lệ.")

    try:
        from rtde_receive import RTDEReceiveInterface
    except Exception as exc:
        raise SystemExit("Không import được ur-rtde. Cài requirements-robot.txt trước.") from exc

    cfg_path = Path(a.camera_config)
    if not cfg_path.exists(): raise SystemExit(f"Không tìm thấy camera config: {cfg_path}")
    cfg = yaml.safe_load(cfg_path.read_text(encoding="utf-8")) or {}
    camera_cfg = dict(cfg.get("camera", {}))
    camera_cfg["width"], camera_cfg["height"] = width, height
    camera_cfg["spatial_filter"] = cfg.get("depth", {}).get("spatial_filter", {})
    cam = RealSenseD455f(camera_cfg)
    dictionary, board = make_charuco_board(sx, sy, square_m, marker_m, dictionary_name)
    samples_path = Path(a.samples); samples_path.parent.mkdir(parents=True, exist_ok=True)
    samples = json.loads(samples_path.read_text(encoding="utf-8")) if samples_path.exists() else []
    receiver = None
    try:
        camera_info = cam.start()
        if int(camera_info.get("active_color_profile", "0x0@").split("x")[0]) != width:
            raise RuntimeError("RealSense RGB width không khớp intrinsic JSON.")
        receiver = RTDEReceiveInterface(robot_ip)
        print("\nREAD-ONLY HAND-EYE CAPTURE — KHÔNG CÓ LỆNH ĐIỀU KHIỂN ROBOT")
        print("Robot IP:", robot_ip, "| Camera:", camera_info)
        print(f"ChArUco: {sx}x{sy} squares, square={square_m*1000:.1f}mm, marker={marker_m*1000:.1f}mm, {dictionary_name}")
        print("Cố định bảng. Dùng Teach Pendant đưa robot đến tư thế, chờ đứng yên, nhấn S để lưu; Q để thoát.")
        print("Giữ nguyên TCP, camera mount và bảng trong toàn bộ phiên capture.")
        while True:
            frame = cam.get_frame()
            if frame.color_bgr.shape[1] != width or frame.color_bgr.shape[0] != height:
                raise RuntimeError("Kích thước RGB thực tế không khớp intrinsic JSON.")
            target = detect_charuco_pose(frame.color_bgr, board, dictionary, K, D, a.min_corners)
            preview = frame.color_bgr.copy()
            if target:
                pts = np.asarray(target["corners"], dtype=np.float32).reshape(-1, 1, 2)
                ids = np.asarray(target["corner_ids"], dtype=np.int32).reshape(-1, 1)
                cv2.aruco.drawDetectedCornersCharuco(preview, pts, ids)
                msg = f"CHARUCO OK {target['detected_corner_count']} | RMSE {target['reprojection_rmse_px']:.2f}px | S save"
                color = (0, 255, 0)
            else:
                msg, color = "CHARUCO NOT VALID - adjust view / focus / lighting", (0, 0, 255)
            cv2.putText(preview, msg, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, .48, color, 2)
            cv2.putText(preview, f"Samples: {len(samples)} | frame: {frame.frame_number}", (10, 52),
                        cv2.FONT_HERSHEY_SIMPLEX, .52, (255, 255, 0), 2)
            cv2.imshow("D455F ChArUco Hand-Eye Capture (READ ONLY)", preview)
            key = cv2.waitKey(1) & 0xff
            if key in (ord("q"), 27): break
            if key == ord("s") and target:
                # Read pose on both sides of capture; reject if TCP changed during the observation.
                tcp_before = np.asarray(receiver.getActualTCPPose(), dtype=float)
                # Capture a fresh image and matching pose close together after user-triggered save.
                stable_frame = cam.get_frame()
                tcp_after = np.asarray(receiver.getActualTCPPose(), dtype=float)
                delta_xyz = float(np.linalg.norm(tcp_after[:3] - tcp_before[:3]))
                delta_rotvec = float(np.linalg.norm(tcp_after[3:] - tcp_before[3:]))
                if delta_xyz > 0.001 or delta_rotvec > 0.005:
                    print("Rejected: TCP changed during capture. Wait until robot is fully stopped.")
                    continue
                stable_target = detect_charuco_pose(stable_frame.color_bgr, board, dictionary, K, D, a.min_corners)
                if stable_target is None or stable_target["reprojection_rmse_px"] > a.max_reprojection_rmse:
                    print("Rejected: ChArUco not valid in the saved frame.")
                    continue
                sample = {
                    "tcp_pose_m_rad": tcp_after.astype(float).tolist(),
                    "R_target_camera": stable_target["R_target_camera"],
                    "t_target_camera_m": stable_target["t_target_camera_m"],
                    "camera_frame_number": int(stable_frame.frame_number),
                    "camera_timestamp_ms": float(stable_frame.timestamp_ms),
                    "captured_utc": datetime.now(timezone.utc).isoformat(),
                    "charuco_board": {"squares_x": sx, "squares_y": sy, "square_length_m": square_m,
                                      "marker_length_m": marker_m, "dictionary": dictionary_name},
                    "intrinsics_file": str(intr_path),
                    "detected_corner_count": stable_target["detected_corner_count"],
                    "reprojection_rmse_px": stable_target["reprojection_rmse_px"],
                    "tcp_motion_check_translation_m": delta_xyz,
                    "tcp_motion_check_rotation_vector_norm_rad": delta_rotvec,
                }
                samples.append(sample)
                samples_path.write_text(json.dumps(samples, indent=2), encoding="utf-8")
                print(f"Saved sample {len(samples)} | corners={sample['detected_corner_count']} | reprojection={sample['reprojection_rmse_px']:.3f}px")
    finally:
        cam.close()
        if receiver is not None:
            try: receiver.disconnect()
            except Exception: pass
        cv2.destroyAllWindows()

if __name__ == "__main__": main()
