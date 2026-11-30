"""READ-ONLY point validation for UR3e eye-in-hand Hand-Eye calibration.

Workflow:
1) Keep the robot stationary and let Camera 2 see the fixed ChArUco board.
2) Click a point on the physical ChArUco board surface in the live image.
3) The program computes that point in UR Base using the current TCP pose,
   T_tool_camera, camera intrinsics, and the ChArUco board plane.
4) Manually jog the robot with the Teach Pendant until the pin tip touches
   that exact point. Do NOT use this program to move the robot.
5) Press C while the pin is touching. The program reads TCP and computes the
   pin-tip Base position using the confirmed offset +16 mm along Tool Z.
6) It reports the XYZ error between the camera-predicted point and pin tip.

This program opens RTDEReceive only. It sends no robot or gripper commands.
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
from camera2.handeye_calibration import _pose_to_transform


def load_intrinsics(path: Path):
    data = json.loads(path.read_text(encoding="utf-8"))
    K = np.asarray(data["camera_matrix"], dtype=np.float64)
    D = np.asarray(data["distortion_coefficients"], dtype=np.float64).reshape(-1, 1)
    if K.shape != (3, 3) or not np.isfinite(K).all() or not np.isfinite(D).all():
        raise ValueError("Intrinsic file has invalid camera_matrix/distortion_coefficients")
    return K, D, data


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
        dictionary = aruco.getPredefinedDictionary(aruco.DICT_5X5_100)
        if hasattr(aruco, "ArucoDetector"):
            marker_corners, marker_ids, _ = aruco.ArucoDetector(
                dictionary, params
            ).detectMarkers(gray)
        else:
            marker_corners, marker_ids, _ = aruco.detectMarkers(
                gray, dictionary, parameters=params
            )
        if marker_ids is None or len(marker_ids) < 4:
            return None, None
        count, cc, ids = aruco.interpolateCornersCharuco(
            marker_corners, marker_ids, gray, board
        )
        if cc is None or ids is None or int(count) < min_corners:
            return None, None

    if cc is None or ids is None or len(ids) < min_corners:
        return None, None

    obj, img = board.matchImagePoints(cc, ids)
    if obj is None or img is None or len(obj) < min_corners:
        return None, None

    ok, rvec, tvec = cv2.solvePnP(
        np.asarray(obj, dtype=np.float32),
        np.asarray(img, dtype=np.float32),
        K, D,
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
    return T_camera_board, {
        "corner_count": int(len(ids)),
        "reprojection_rmse_px": rmse,
    }


def pixel_to_board_plane_camera(pixel_uv, T_camera_board, K, D):
    """Intersect the undistorted camera ray for pixel (u,v) with board z=0."""
    uv = np.asarray(pixel_uv, dtype=np.float64).reshape(1, 1, 2)
    normalized = cv2.undistortPoints(uv, K, D).reshape(2)
    ray_camera = np.array([normalized[0], normalized[1], 1.0], dtype=np.float64)

    R_camera_board = T_camera_board[:3, :3]
    t_camera_board = T_camera_board[:3, 3]

    # Board plane in Camera coordinates: n dot (X - t) = 0.
    normal_camera = R_camera_board[:, 2]
    denominator = float(np.dot(normal_camera, ray_camera))
    if abs(denominator) < 1e-9:
        raise ValueError("Camera ray is nearly parallel to the ChArUco board plane.")

    scale = float(np.dot(normal_camera, t_camera_board) / denominator)
    if scale <= 0:
        raise ValueError("Selected pixel ray intersects the board plane behind the camera.")

    point_camera = scale * ray_camera
    point_board = np.linalg.inv(T_camera_board) @ np.append(point_camera, 1.0)
    if abs(float(point_board[2])) > 0.005:
        raise ValueError("Pixel-to-plane intersection is inconsistent with board plane.")
    return point_camera, point_board[:3]


def get_robot_ip(args):
    robot_cfg = yaml.safe_load(Path(args.robot_config).read_text(encoding="utf-8")) or {}
    return args.ip or str(robot_cfg.get("robot", {}).get("ip", "192.168.1.10"))


def main():
    parser = argparse.ArgumentParser(
        description="READ-ONLY click-a-point absolute Hand-Eye validation"
    )
    parser.add_argument("--ip", default=None)
    parser.add_argument("--robot-config", default="config/ur3e_real.runtime.yaml")
    parser.add_argument("--camera-config", default="config/camera2_d455f.yaml")
    parser.add_argument("--intrinsics", default="camera2/calibration/d455f_rgb_intrinsics_640x480.json")
    parser.add_argument("--handeye", default="config/handeye_calibration_d455f_v2.json")
    parser.add_argument("--output", default="camera2/captures/handeye_point_validation.json")
    parser.add_argument("--squares-x", type=int, default=7)
    parser.add_argument("--squares-y", type=int, default=5)
    parser.add_argument("--square-length-m", type=float, default=0.035)
    parser.add_argument("--marker-length-m", type=float, default=0.026)
    parser.add_argument("--min-corners", type=int, default=12)
    parser.add_argument("--pin-offset-m", type=float, default=0.016,
                        help="Pin tip is +Tool Z from TCP; default 16 mm.")
    args = parser.parse_args()

    if not hasattr(cv2, "aruco"):
        raise SystemExit("Thiếu cv2.aruco; cần opencv-contrib-python.")

    camera_cfg_all = yaml.safe_load(
        Path(args.camera_config).read_text(encoding="utf-8")
    ) or {}
    camera_cfg = dict(camera_cfg_all.get("camera", {}))
    camera_cfg["spatial_filter"] = camera_cfg_all.get("depth", {}).get(
        "spatial_filter", {}
    )

    ip = get_robot_ip(args)
    K, D, intrinsic_meta = load_intrinsics(Path(args.intrinsics))
    handeye = json.loads(Path(args.handeye).read_text(encoding="utf-8"))
    if handeye.get("transform_name") != "T_tool_camera":
        raise SystemExit("Hand-Eye file must declare transform_name='T_tool_camera'.")
    T_tool_camera = np.asarray(handeye["matrix"], dtype=np.float64)
    if T_tool_camera.shape != (4, 4) or not np.isfinite(T_tool_camera).all():
        raise SystemExit("Invalid Hand-Eye matrix.")

    aruco = cv2.aruco
    _, board = make_charuco(
        aruco, args.squares_x, args.squares_y,
        args.square_length_m, args.marker_length_m
    )

    cam = RealSenseD455f(camera_cfg)
    receiver = None
    selected_pixel = None
    target = None
    target_record = None
    contact_record = None
    latest_preview = None

    def on_mouse(event, x, y, flags, userdata):
        nonlocal selected_pixel
        if event == cv2.EVENT_LBUTTONDOWN:
            selected_pixel = (int(x), int(y))

    try:
        from rtde_receive import RTDEReceiveInterface
        print("READ-ONLY: chỉ RTDEReceive + Camera 2; không có lệnh robot/gripper.")
        print("Robot IP:", ip)
        print("Camera:", cam.start())
        receiver = RTDEReceiveInterface(ip)

        window = "Hand-Eye point validation | READ ONLY"
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        cv2.setMouseCallback(window, on_mouse)

        print("\nHUONG DAN:")
        print("- Giữ robot đứng yên, để Camera 2 nhìn rõ bàn ChArUco.")
        print("- Click vào điểm vật lý trên mặt phẳng bàn mà đầu đinh có thể chạm.")
        print("- Đợi chương trình báo TARGET XYZ.")
        print("- Dùng Teach Pendant (thủ công) đưa đầu đinh chạm đúng điểm.")
        print("- Khi đầu đinh đang chạm, nhấn C để đọc TCP và so sánh.")
        print("- Nhấn R để chọn lại điểm; Q/Esc để thoát.")
        print("Pin offset: +Z Tool =", args.pin_offset_m, "m")

        while True:
            frame = cam.get_frame()
            pose_before = [float(v) for v in receiver.getActualTCPPose()]
            T_camera_board, info = detect_pose(
                frame.color_bgr, aruco, board, K, D, args.min_corners
            )
            pose_after = [float(v) for v in receiver.getActualTCPPose()]

            moving = (
                np.linalg.norm(np.asarray(pose_after[:3]) - np.asarray(pose_before[:3])) > 0.0015
                or np.linalg.norm(np.asarray(pose_after[3:]) - np.asarray(pose_before[3:])) > 0.008
            )
            preview = frame.color_bgr.copy()

            if T_camera_board is not None and not moving:
                status = (
                    f"BOARD OK {info['corner_count']} corners "
                    f"RMSE {info['reprojection_rmse_px']:.2f}px"
                )
                color = (0, 220, 0)
            elif moving:
                status, color = "TCP MOVING - wait until stopped", (0, 0, 255)
            else:
                status, color = "ChArUco not reliable/in view", (0, 0, 255)

            cv2.putText(preview, status, (8, 24), cv2.FONT_HERSHEY_SIMPLEX,
                        0.48, color, 2)
            cv2.putText(preview, "Click target | C=capture contact | R=reset | Q=quit",
                        (8, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1)

            if selected_pixel is not None:
                if T_camera_board is None or moving:
                    print("Click rejected: board pose invalid or robot moving.")
                    selected_pixel = None
                else:
                    try:
                        point_camera, point_board = pixel_to_board_plane_camera(
                            selected_pixel, T_camera_board, K, D
                        )
                        T_base_tool = _pose_to_transform(pose_after)
                        point_camera_h = np.append(point_camera, 1.0)
                        point_base_h = T_base_tool @ T_tool_camera @ point_camera_h
                        target = point_base_h[:3].copy()
                        target_record = {
                            "captured_utc": datetime.now(timezone.utc).isoformat(),
                            "pixel_uv": list(selected_pixel),
                            "point_board_m": point_board.tolist(),
                            "point_camera_m": point_camera.tolist(),
                            "target_point_base_m": target.tolist(),
                            "tcp_pose_at_target_m_rad": pose_after,
                            "charuco": info,
                            "T_camera_board": T_camera_board.tolist(),
                        }
                        print("\nTARGET POINT")
                        print("Pixel (u,v):", selected_pixel)
                        print("Point on board (m):", np.round(point_board, 6).tolist())
                        print("Target Base XYZ (m):", np.round(target, 6).tolist())
                        print("Target Base XYZ (mm):", np.round(target * 1000, 2).tolist())
                        contact_record = None
                    except Exception as exc:
                        print("Could not calculate selected point:", exc)
                    selected_pixel = None

            if target is not None:
                cv2.putText(preview, "TARGET SET - manually touch it, then press C",
                            (8, 74), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 200, 255), 1)
                # Draw click marker if the selected pixel is available in the record.
                uv = target_record["pixel_uv"]
                cv2.drawMarker(preview, tuple(uv), (0, 255, 255),
                               cv2.MARKER_CROSS, 18, 2)

            cv2.imshow(window, preview)
            key = cv2.waitKey(1) & 0xFF

            if key in (ord("q"), 27):
                break
            if key == ord("r"):
                target = None
                target_record = None
                contact_record = None
                print("Target cleared. Click a new point.")
            if key == ord("c"):
                if target is None or target_record is None:
                    print("No target selected. Click a point first.")
                    continue
                pose_contact = [float(v) for v in receiver.getActualTCPPose()]
                T_base_tool_contact = _pose_to_transform(pose_contact)

                # Confirmed geometry: pin tip is 16 mm outward along +Tool Z.
                pin_in_tool = np.array(
                    [0.0, 0.0, float(args.pin_offset_m), 1.0], dtype=np.float64
                )
                pin_base = (T_base_tool_contact @ pin_in_tool)[:3]
                error = pin_base - target
                distance_mm = float(np.linalg.norm(error) * 1000.0)

                contact_record = {
                    "captured_utc": datetime.now(timezone.utc).isoformat(),
                    "tcp_pose_at_contact_m_rad": pose_contact,
                    "pin_offset_tool_m": [0.0, 0.0, float(args.pin_offset_m)],
                    "pin_tip_base_m": pin_base.tolist(),
                    "target_point_base_m": target.tolist(),
                    "error_pin_minus_target_m": error.tolist(),
                    "error_xyz_mm": (error * 1000.0).tolist(),
                    "error_distance_mm": distance_mm,
                }
                payload = {
                    "created_utc": datetime.now(timezone.utc).isoformat(),
                    "robot_ip": ip,
                    "camera_serial": camera_cfg.get("serial"),
                    "intrinsics_file": args.intrinsics,
                    "intrinsics_reprojection_rms_px": intrinsic_meta.get("reprojection_rms_px"),
                    "handeye_file": args.handeye,
                    "handeye_method": handeye.get("method"),
                    "pin_offset_tool_m": [0.0, 0.0, float(args.pin_offset_m)],
                    "target": target_record,
                    "contact": contact_record,
                    "robot_commands_sent": False,
                    "validation_scope": "Single-point physical contact check; not a complete workspace accuracy map.",
                }
                out = Path(args.output)
                out.parent.mkdir(parents=True, exist_ok=True)
                out.write_text(json.dumps(payload, indent=2), encoding="utf-8")

                print("\nCONTACT CAPTURED (READ ONLY)")
                print("Pin tip Base XYZ (m):", np.round(pin_base, 6).tolist())
                print("Pin tip Base XYZ (mm):", np.round(pin_base * 1000, 2).tolist())
                print("Error X,Y,Z (mm):", np.round(error * 1000, 2).tolist())
                print("3D distance error (mm):", round(distance_mm, 3))
                print("Saved:", out)

    finally:
        cam.close()
        if receiver is not None:
            try:
                receiver.disconnect()
            except Exception:
                pass
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
