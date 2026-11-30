"""Eye-in-hand calibration helpers for a fixed ChArUco board.

OpenCV calibrateHandEye returns ^tool T_camera when supplied with
^base T_tool and ^camera T_target observations. This module never commands
robot motion or I/O.
"""
from __future__ import annotations
import json
from pathlib import Path
from typing import Sequence
import cv2
import numpy as np


def make_charuco_board(squares_x: int, squares_y: int, square_length_m: float,
                       marker_length_m: float, dictionary_name: str = "DICT_5X5_100"):
    if not hasattr(cv2, "aruco"):
        raise RuntimeError("cv2.aruco không khả dụng; cần opencv-contrib-python.")
    aruco = cv2.aruco
    if not hasattr(aruco, dictionary_name):
        raise ValueError(f"Dictionary không hỗ trợ: {dictionary_name}")
    dictionary = aruco.getPredefinedDictionary(getattr(aruco, dictionary_name))
    if hasattr(aruco, "CharucoBoard"):
        board = aruco.CharucoBoard((int(squares_x), int(squares_y)),
                                   float(square_length_m), float(marker_length_m), dictionary)
    else:
        board = aruco.CharucoBoard_create(int(squares_x), int(squares_y),
                                          float(square_length_m), float(marker_length_m), dictionary)
    return dictionary, board


def detect_charuco_pose(image_bgr: np.ndarray, board, dictionary,
                        camera_matrix: np.ndarray, distortion: np.ndarray,
                        min_corners: int = 8):
    """Return ^camera T_target from ChArUco correspondences, or None."""
    aruco = cv2.aruco
    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
    if hasattr(aruco, "CharucoDetector"):
        result = aruco.CharucoDetector(board).detectBoard(gray)
        corners, ids = result[0], result[1]
    else:
        params = aruco.DetectorParameters() if hasattr(aruco, "DetectorParameters") else aruco.DetectorParameters_create()
        if hasattr(aruco, "ArucoDetector"):
            marker_corners, marker_ids, _ = aruco.ArucoDetector(dictionary, params).detectMarkers(gray)
        else:
            marker_corners, marker_ids, _ = aruco.detectMarkers(gray, dictionary, parameters=params)
        if marker_ids is None or len(marker_ids) < 4:
            return None
        count, corners, ids = aruco.interpolateCornersCharuco(marker_corners, marker_ids, gray, board)
        if corners is None or ids is None or int(count) < min_corners:
            return None
    if corners is None or ids is None or len(ids) < min_corners:
        return None

    # Board API returns matching 3-D object points and 2-D image points by IDs.
    object_points, image_points = board.matchImagePoints(corners, ids)
    if object_points is None or image_points is None or len(object_points) < min_corners:
        return None
    object_points = np.asarray(object_points, dtype=np.float64).reshape(-1, 3)
    image_points = np.asarray(image_points, dtype=np.float64).reshape(-1, 2)
    ok, rvec, tvec = cv2.solvePnP(object_points, image_points, camera_matrix,
                                 distortion, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        return None
    projected, _ = cv2.projectPoints(object_points, rvec, tvec, camera_matrix, distortion)
    residual = projected.reshape(-1, 2) - image_points
    rmse = float(np.sqrt(np.mean(np.sum(residual ** 2, axis=1))))
    if not np.isfinite(rmse) or rmse > 2.0:
        return None
    rotation, _ = cv2.Rodrigues(rvec)
    return {
        "R_target_camera": rotation.tolist(),
        "t_target_camera_m": tvec.reshape(3).astype(float).tolist(),
        "corners": image_points.astype(float).tolist(),
        "corner_ids": np.asarray(ids).reshape(-1).astype(int).tolist(),
        "reprojection_rmse_px": rmse,
        "detected_corner_count": int(len(image_points)),
    }


def tcp_pose_to_R_t(pose_m_rad: Sequence[float]):
    if len(pose_m_rad) != 6:
        raise ValueError("TCP pose must be [x,y,z,rx,ry,rz] in metres/radians")
    xyz = np.asarray(pose_m_rad[:3], dtype=np.float64).reshape(3, 1)
    rotvec = np.asarray(pose_m_rad[3:6], dtype=np.float64).reshape(3, 1)
    R, _ = cv2.Rodrigues(rotvec)
    return R, xyz


def _pose_to_transform(pose_m_rad):
    R, t = tcp_pose_to_R_t(pose_m_rad)
    T = np.eye(4, dtype=np.float64); T[:3, :3] = R; T[:3, 3] = t.reshape(3)
    return T


def _rotation_angle_rad(R_a, R_b):
    rel = np.asarray(R_a).T @ np.asarray(R_b)
    return float(np.arccos(np.clip((np.trace(rel) - 1.0) * 0.5, -1.0, 1.0)))


def evaluate_handeye_consistency(samples: list[dict], T_tool_camera,
        *, max_translation_rms_m: float = 0.005,
        max_rotation_rms_rad: float = np.deg2rad(2.0)) -> dict:
    if len(samples) < 12:
        raise ValueError(f"Cần ít nhất 12 pose đa dạng; hiện có {len(samples)}")
    T_tool_camera = np.asarray(T_tool_camera, dtype=np.float64)
    if T_tool_camera.shape != (4, 4) or not np.isfinite(T_tool_camera).all():
        raise ValueError("T_tool_camera phải là ma trận 4x4 hữu hạn")
    target_base, tcp_pos, tcp_rot, reproj = [], [], [], []
    for i, sample in enumerate(samples):
        T_base_tool = _pose_to_transform(sample["tcp_pose_m_rad"])
        R_camera_target = np.asarray(sample["R_target_camera"], dtype=np.float64)
        t_camera_target = np.asarray(sample["t_target_camera_m"], dtype=np.float64).reshape(3)
        if R_camera_target.shape != (3, 3) or not np.isfinite(R_camera_target).all() or not np.isfinite(t_camera_target).all():
            raise ValueError(f"Sample {i} có target pose không hợp lệ")
        T_camera_target = np.eye(4); T_camera_target[:3, :3] = R_camera_target; T_camera_target[:3, 3] = t_camera_target
        target_base.append(T_base_tool @ T_tool_camera @ T_camera_target)
        tcp_pos.append(T_base_tool[:3, 3]); tcp_rot.append(T_base_tool[:3, :3])
        if sample.get("reprojection_rmse_px") is not None: reproj.append(float(sample["reprojection_rmse_px"]))
    translations = np.asarray([T[:3, 3] for T in target_base])
    mean_t = translations.mean(axis=0)
    tres = np.linalg.norm(translations - mean_t, axis=1)
    rotation_sum = np.sum([T[:3, :3] for T in target_base], axis=0)
    U, _, Vt = np.linalg.svd(rotation_sum); mean_R = U @ Vt
    if np.linalg.det(mean_R) < 0: U[:, -1] *= -1; mean_R = U @ Vt
    rres = np.asarray([_rotation_angle_rad(mean_R, T[:3, :3]) for T in target_base])
    positions = np.asarray(tcp_pos)
    pspan = np.linalg.norm(positions[:, None] - positions[None, :], axis=2)
    rspan = [_rotation_angle_rad(tcp_rot[i], tcp_rot[j]) for i in range(len(tcp_rot)) for j in range(i+1, len(tcp_rot))]
    trms = float(np.sqrt(np.mean(tres**2))); rrms = float(np.sqrt(np.mean(rres**2)))
    return {
        "sample_count": len(samples),
        "fixed_target_base_translation_mean_m": mean_t.astype(float).tolist(),
        "target_translation_rms_mm": trms * 1000,
        "target_translation_max_mm": float(tres.max() * 1000),
        "target_rotation_rms_deg": float(np.rad2deg(rrms)),
        "target_rotation_max_deg": float(np.rad2deg(rres.max())),
        "tcp_translation_span_mm": float(pspan.max() * 1000),
        "tcp_rotation_span_deg": float(np.rad2deg(max(rspan, default=0))),
        "reprojection_rmse_mean_px": float(np.mean(reproj)) if reproj else None,
        "within_consistency_gates": bool(trms <= max_translation_rms_m and rrms <= max_rotation_rms_rad),
        "note": "Internal fixed-target consistency only; independently validate against a measured point before robot motion."
    }


def calibrate_handeye(samples: list[dict], method: str = "TSAI") -> dict:
    if len(samples) < 12:
        raise ValueError(f"Cần ít nhất 12 pose đa dạng; hiện có {len(samples)}")
    R_g2b, t_g2b, R_t2c, t_t2c = [], [], [], []
    for i, sample in enumerate(samples):
        R, t = tcp_pose_to_R_t(sample["tcp_pose_m_rad"])
        Rt = np.asarray(sample["R_target_camera"], dtype=np.float64)
        tt = np.asarray(sample["t_target_camera_m"], dtype=np.float64).reshape(3, 1)
        if Rt.shape != (3, 3) or not np.isfinite(Rt).all() or not np.isfinite(tt).all():
            raise ValueError(f"Sample {i} có target pose không hợp lệ")
        R_g2b.append(R); t_g2b.append(t); R_t2c.append(Rt); t_t2c.append(tt)
    methods = {"TSAI": cv2.CALIB_HAND_EYE_TSAI, "PARK": cv2.CALIB_HAND_EYE_PARK,
               "HORAUD": cv2.CALIB_HAND_EYE_HORAUD, "ANDREFF": cv2.CALIB_HAND_EYE_ANDREFF,
               "DANIILIDIS": cv2.CALIB_HAND_EYE_DANIILIDIS}
    key = method.upper()
    if key not in methods: raise ValueError(f"Unsupported method {method}; use {sorted(methods)}")
    R_camera_tool, t_camera_tool = cv2.calibrateHandEye(R_g2b, t_g2b, R_t2c, t_t2c, method=methods[key])
    T_tool_camera = np.eye(4); T_tool_camera[:3, :3] = R_camera_tool; T_tool_camera[:3, 3] = np.asarray(t_camera_tool).reshape(3)
    return {
        "transform_name": "T_tool_camera",
        "meaning": "^tool T_camera; maps camera-frame points into active TCP/tool frame",
        "units": "metres and radians", "method": key, "sample_count": len(samples),
        "matrix": T_tool_camera.tolist(),
        "consistency_validation": evaluate_handeye_consistency(samples, T_tool_camera)
    }


def main():
    import argparse
    p = argparse.ArgumentParser(description="Solve eye-in-hand transform from ChArUco samples")
    p.add_argument("--samples", required=True); p.add_argument("--output", default="config/handeye_calibration_d455f.json")
    p.add_argument("--method", default="TSAI"); a = p.parse_args()
    samples = json.loads(Path(a.samples).read_text(encoding="utf-8"))
    result = calibrate_handeye(samples, a.method)
    out = Path(a.output); out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result["consistency_validation"], indent=2))
    if not result["consistency_validation"]["within_consistency_gates"]:
        print("FAIL: không dùng ma trận này cho lập kế hoạch gắp.")
    else:
        print("Internal consistency PASS; vẫn cần kiểm tra độc lập bằng điểm chuẩn đo được.")
    print(f"Saved: {out}; không có lệnh chuyển động robot.")

if __name__ == "__main__": main()
