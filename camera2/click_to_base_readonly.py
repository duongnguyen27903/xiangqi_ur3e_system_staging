"""
Camera-2 click-to-Base point capture for UR3e (READ-ONLY).

- Opens Intel RealSense D455F color + depth and aligns depth to color.
- Lets the operator click a pixel in the live color image.
- Uses the aligned depth and RGB intrinsics to calculate Camera XYZ.
- Uses RTDEReceive.getActualTCPPose() and T_tool_camera to calculate Base XYZ.
- Saves candidates in a JSON structure compatible with compare_candidate_to_cell.py.

SAFETY:
- This program does NOT import RTDEControl, Dashboard, gripper, socket,
  robot I/O, or send robot motion commands.
- Jog only manually with the Teach Pendant, and only when necessary.
- The robot must be fully stationary when saving a point.
- This is a coordinate-measurement utility, NOT a pick-and-place program.
"""

from __future__ import annotations

import argparse
import json
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import pyrealsense2 as rs
import yaml

from camera2.handeye_calibration import _pose_to_transform


WINDOW = "UR3e Camera-2 click point (READ ONLY)"


def load_json(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def load_camera_intrinsics(path: Path) -> tuple[np.ndarray, np.ndarray, dict[str, Any]]:
    data = load_json(path)
    K = np.asarray(data["camera_matrix"], dtype=np.float64)
    D = np.asarray(data["distortion_coefficients"], dtype=np.float64).reshape(-1, 1)

    if K.shape != (3, 3) or not np.isfinite(K).all() or not np.isfinite(D).all():
        raise ValueError("Invalid camera intrinsics: expected finite 3x3 camera_matrix and distortion_coefficients")

    width = int(data.get("image_width", data.get("width", 640)))
    height = int(data.get("image_height", data.get("height", 480)))
    return K, D, {"width": width, "height": height, **data}


def load_handeye(path: Path) -> np.ndarray:
    data = load_json(path)
    if data.get("transform_name") != "T_tool_camera":
        raise ValueError("Hand-Eye file must declare transform_name='T_tool_camera'")

    T = np.asarray(data.get("matrix"), dtype=np.float64)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError("Hand-Eye matrix must be a finite 4x4 matrix")

    if not np.allclose(T[3], [0, 0, 0, 1], atol=1e-6):
        raise ValueError("Invalid homogeneous transform last row")
    return T


def load_camera_config(path: Path) -> dict[str, Any]:
    root = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    camera = dict(root.get("camera", {}))
    if not camera:
        raise ValueError(f"No 'camera' section found in {path}")
    return camera


def start_realsense(camera_cfg: dict[str, Any], width: int, height: int, fps: int):
    pipeline = rs.pipeline()
    config = rs.config()

    serial = camera_cfg.get("serial")
    if serial:
        config.enable_device(str(serial))

    config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
    config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)

    profile = pipeline.start(config)
    align = rs.align(rs.stream.color)

    depth_sensor = profile.get_device().first_depth_sensor()
    depth_scale = float(depth_sensor.get_depth_scale())

    color_profile = profile.get_stream(rs.stream.color).as_video_stream_profile()
    actual = color_profile.get_intrinsics()

    if actual.width != width or actual.height != height:
        pipeline.stop()
        raise RuntimeError(
            f"RealSense color profile is {actual.width}x{actual.height}, "
            f"but intrinsics file expects {width}x{height}"
        )

    return pipeline, align, depth_scale, actual


def get_aligned_frames(pipeline, align):
    frames = pipeline.wait_for_frames()
    aligned = align.process(frames)
    color = aligned.get_color_frame()
    depth = aligned.get_depth_frame()
    if not color or not depth:
        return None, None, None
    color_image = np.asanyarray(color.get_data())
    return color_image, depth, int(color.get_frame_number())


def depth_median(depth_frame, u: int, v: int, radius: int, depth_scale: float) -> float | None:
    values = []
    for yy in range(max(0, v - radius), min(depth_frame.get_height(), v + radius + 1)):
        for xx in range(max(0, u - radius), min(depth_frame.get_width(), u + radius + 1)):
            raw = depth_frame.get_distance(xx, yy)
            if np.isfinite(raw) and raw > 0:
                values.append(float(raw))

    if not values:
        return None

    # Reject obvious foreground/background outliers around the clicked pixel.
    vals = np.asarray(values, dtype=np.float64)
    med = float(np.median(vals))
    inliers = vals[np.abs(vals - med) <= max(0.008, 0.03 * med)]
    if len(inliers) == 0:
        return med
    return float(np.median(inliers))


def pixel_depth_to_camera_xyz(
    u: int,
    v: int,
    z_m: float,
    rs_intrinsics
) -> np.ndarray:
    point = rs.rs2_deproject_pixel_to_point(
        rs_intrinsics,
        [float(u), float(v)],
        float(z_m)
    )
    return np.asarray(point, dtype=np.float64)


def camera_to_base(
    camera_xyz_m: np.ndarray, tcp_pose_m_rad: list[float], T_tool_camera: np.ndarray
) -> np.ndarray:
    T_base_tool = _pose_to_transform(tcp_pose_m_rad)
    point_camera_h = np.array(
        [camera_xyz_m[0], camera_xyz_m[1], camera_xyz_m[2], 1.0], dtype=np.float64
    )
    point_base = T_base_tool @ T_tool_camera @ point_camera_h
    return point_base[:3]


def robot_stationary(
    pose_before: list[float],
    pose_after: list[float],
    translation_limit_mm: float,
    rotation_vector_limit_rad: float,
) -> bool:
    dp = np.linalg.norm(np.asarray(pose_after[:3]) - np.asarray(pose_before[:3]))
    # Conservative small-motion gate. The rotation-vector difference is not
    # used as a formal relative-rotation metric.
    dr = np.linalg.norm(np.asarray(pose_after[3:]) - np.asarray(pose_before[3:]))
    return bool(dp <= translation_limit_mm / 1000.0 and dr <= rotation_vector_limit_rad)


class ClickState:
    def __init__(self):
        self.pixel: tuple[int, int] | None = None

    def callback(self, event, x, y, flags, userdata):
        if event == cv2.EVENT_LBUTTONDOWN:
            self.pixel = (int(x), int(y))


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Click a point in Camera-2 image and calculate its UR Base XYZ (READ-ONLY)"
    )
    ap.add_argument("--ip", default=None)
    ap.add_argument("--robot-config", default="config/ur3e_real.yaml")
    ap.add_argument("--camera-config", default="config/camera2_d455f.yaml")
    ap.add_argument("--intrinsics", default="camera2/calibration/d455f_rgb_intrinsics_640x480.json")
    ap.add_argument("--handeye", default="config/handeye_calibration_d455f_tcp175.json")
    ap.add_argument("--output", default="camera2/captures/pick_targets_latest.json")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--depth-radius", type=int, default=3)
    ap.add_argument("--min-depth-m", type=float, default=0.05)
    ap.add_argument("--max-depth-m", type=float, default=1.5)
    ap.add_argument("--stationary-translation-mm", type=float, default=1.5)
    ap.add_argument("--stationary-rotation-rad", type=float, default=0.008)
    args = ap.parse_args()

    robot_cfg = yaml.safe_load(Path(args.robot_config).read_text(encoding="utf-8")) or {}
    camera_cfg = load_camera_config(Path(args.camera_config))
    ip = args.ip or str(robot_cfg.get("robot", {}).get("ip", "192.168.1.10"))

    K, D, intrinsic_meta = load_camera_intrinsics(Path(args.intrinsics))
    if intrinsic_meta["width"] != args.width or intrinsic_meta["height"] != args.height:
        raise SystemExit(
            f"Resolution mismatch: intrinsic file is {intrinsic_meta['width']}x{intrinsic_meta['height']}, "
            f"requested stream is {args.width}x{args.height}"
        )

    T_tool_camera = load_handeye(Path(args.handeye))
    out_path = Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    try:
        from rtde_receive import RTDEReceiveInterface
    except Exception as exc:
        raise SystemExit("Cannot import ur-rtde RTDEReceiveInterface; install robot requirements.") from exc

    pipeline = None
    receiver = None
    click = ClickState()
    candidates: list[dict[str, Any]] = []
    latest: dict[str, Any] | None = None
    latest_frame_number = None

    print("READ-ONLY: RTDEReceive + RealSense only. No robot/gripper/I/O commands.")
    print("Robot IP:", ip)
    print("Hand-Eye:", args.handeye)
    print("TCP must be the same active TCP used during this Hand-Eye calibration.")
    print("Click a physical point visible in the aligned color/depth image.")
    print("Keys: S = save selected point, C = clear selection, Q/ESC = quit.")
    print("Important: click a point with a valid depth surface; avoid edges, glare and occlusion.")

    try:
        pipeline, align, depth_scale, rs_intrinsics = start_realsense(
            camera_cfg, args.width, args.height, args.fps
        )
        receiver = RTDEReceiveInterface(ip)

        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        cv2.setMouseCallback(WINDOW, click.callback)

        while True:
            pose_before = [float(x) for x in receiver.getActualTCPPose()]
            color, depth_frame, frame_number = get_aligned_frames(pipeline, align)
            pose_after = [float(x) for x in receiver.getActualTCPPose()]
            if color is None:
                continue

            stationary = robot_stationary(
                pose_before, pose_after,
                args.stationary_translation_mm,
                args.stationary_rotation_rad,
            )

            display = color.copy()
            latest = None
            latest_frame_number = frame_number

            if click.pixel is not None:
                u, v = click.pixel
                if 0 <= u < args.width and 0 <= v < args.height:
                    z = depth_median(depth_frame, u, v, args.depth_radius, depth_scale)
                    if z is not None and args.min_depth_m <= z <= args.max_depth_m:
                        camera_xyz = pixel_depth_to_camera_xyz(u, v, z, rs_intrinsics)
                        base_xyz = camera_to_base(camera_xyz, pose_after, T_tool_camera)
                        latest = {
                            "pixel_uv": [u, v],
                            "depth_m": float(z),
                            "camera_xyz_m": camera_xyz.tolist(),
                            "base_xyz_m": base_xyz.tolist(),
                            "tcp_pose_m_rad": pose_after,
                            "frame_number": frame_number,
                            "robot_stationary": stationary,
                        }
                        cv2.drawMarker(display, (u, v), (0, 255, 255),
                                       cv2.MARKER_CROSS, 18, 2)
                        cv2.circle(display, (u, v), 5, (0, 255, 255), 1)
                        cv2.putText(
                            display,
                            f"Base XYZ: {base_xyz[0]:.4f}, {base_xyz[1]:.4f}, {base_xyz[2]:.4f} m",
                            (8, args.height - 35), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                            (0, 255, 0), 1, cv2.LINE_AA
                        )
                        cv2.putText(
                            display, f"Depth {z:.3f} m | pixel ({u},{v})",
                            (8, args.height - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                            (0, 255, 255), 1, cv2.LINE_AA
                        )
                    else:
                        cv2.putText(display, "No valid depth at selected pixel",
                                    (8, args.height - 15), cv2.FONT_HERSHEY_SIMPLEX,
                                    0.5, (0, 0, 255), 1, cv2.LINE_AA)

            status = "ROBOT STATIONARY" if stationary else "CHECK TCP STABILITY"
            cv2.putText(display, status, (8, 22), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, (0, 220, 0) if stationary else (0, 0, 255), 2)
            cv2.putText(display, f"Saved candidates: {len(candidates)} | Click point, S save, C clear, Q quit",
                        (8, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 0), 1, cv2.LINE_AA)

            cv2.imshow(WINDOW, display)
            key = cv2.waitKey(1) & 0xFF

            if key in (ord("q"), 27):
                break
            elif key == ord("c"):
                click.pixel = None
                latest = None
            elif key == ord("s"):
                if latest is None:
                    print("Rejected: select a pixel with valid depth first.")
                    continue
                if not latest["robot_stationary"]:
                    print("Rejected: TCP is not stationary.")
                    continue

                idx = len(candidates)
                candidates.append({
                    "candidate_index": idx,
                    "class_name": "manual_click",
                    "detector_source": "manual_pixel_selection",
                    **latest,
                    "captured_utc": datetime.now(timezone.utc).isoformat(),
                })
                print(
                    f"Saved candidate #{idx}: pixel={latest['pixel_uv']} "
                    f"Camera XYZ={np.round(latest['camera_xyz_m'], 5).tolist()} m "
                    f"Base XYZ={np.round(latest['base_xyz_m'], 5).tolist()} m"
                )

                selected = candidates[-1]
                payload = {
                    "timestamp": datetime.now(timezone.utc).astimezone().isoformat(),
                    "camera": {
                        "name": camera_cfg.get("name", "RealSense D455F"),
                        "serial": camera_cfg.get("serial"),
                        "active_color_profile": f"{args.width}x{args.height}@{args.fps}",
                        "depth_alignment": "depth aligned to color",
                        "depth_scale_m_per_unit": depth_scale,
                    },
                    "frame_number": latest["frame_number"],
                    "robot_ip": ip,
                    "tcp_pose_m_rad": latest["tcp_pose_m_rad"],
                    "handeye_loaded": True,
                    "handeye_file": args.handeye,
                    "selected_candidate_index": idx,
                    "selected_candidate": selected,
                    "robot_task_event": None,
                    "source_cell_match": None,
                    "last_stable_target": None,
                    "destination_cell_match": None,
                    "candidates": candidates,
                    "motion_commands_sent": False,
                    "gripper_commands_sent": False,
                    "warning": (
                        "Manual-click candidate for offline coordinate validation only. "
                        "This is not a pick command. Verify depth surface, active TCP, "
                        "Hand-Eye, workspace and independent Base reference before any motion."
                    ),
                }
                out_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
                print("Snapshot saved:", out_path)

    finally:
        if receiver is not None:
            try:
                receiver.disconnect()
            except Exception:
                pass
        if pipeline is not None:
            try:
                pipeline.stop()
            except Exception:
                pass
        cv2.destroyAllWindows()

    print(f"Finished. Saved {len(candidates)} candidate(s).")
    print("No robot or gripper commands were sent.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
