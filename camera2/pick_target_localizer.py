"""Position-first 2D/3D localization for Camera 2 detections.

Consumes YOLO or circle-fallback bounding boxes and aligned D455f depth. It can
produce camera-frame XYZ immediately, and Base-frame XYZ only when both the
measured eye-in-hand transform and a stable read-only RTDE TCP pose are present.
This module has no RTDEControl, Dashboard command, gripper or motion API.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
from typing import Sequence

import cv2
import numpy as np

from camera2.depth_localizer import (
    DepthSample,
    sample_depth_roi,
    transform_point,
    intersect_camera_ray_with_base_plane,
)
from camera2.transforms import base_T_camera, validate_transform


@dataclass(frozen=True)
class PickTargetEstimate:
    success_camera: bool
    success_base: bool
    point_camera_m: tuple[float, float, float] | None
    point_base_m: tuple[float, float, float] | None
    depth: DepthSample
    method: str
    reason: str


def tcp_pose_to_transform(pose_m_rad: Sequence[float]) -> np.ndarray:
    """Convert UR [x,y,z,rx,ry,rz] metres/radians into ^base T_tool."""
    if len(pose_m_rad) != 6:
        raise ValueError("RTDE TCP pose must contain 6 values [m,m,m,rad,rad,rad]")
    pose = np.asarray(pose_m_rad, dtype=np.float64)
    if not np.isfinite(pose).all():
        raise ValueError("RTDE TCP pose contains non-finite values")
    rotation, _ = cv2.Rodrigues(pose[3:6].reshape(3, 1))
    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = rotation
    result[:3, 3] = pose[:3]
    return validate_transform(result, "base_T_tool")


def load_handeye_transform(path: str | Path) -> np.ndarray:
    """Read the matrix produced by camera2.handeye_calibration."""
    file_path = Path(path)
    if not file_path.is_file():
        raise FileNotFoundError(f"Chưa có Hand-Eye calibration file: {file_path}")
    payload = json.loads(file_path.read_text(encoding="utf-8"))
    if payload.get("transform_name") != "T_tool_camera":
        raise ValueError("Hand-eye file must declare transform_name='T_tool_camera'")
    return validate_transform(payload.get("matrix"), "T_tool_camera")


def tcp_poses_close(
    pose_before: Sequence[float],
    pose_after: Sequence[float],
    *,
    max_translation_m: float = 0.001,
    max_rotation_rad: float = 0.005,
) -> bool:
    """Reject Base localization if the eye-in-hand camera moved during capture."""
    a = np.asarray(pose_before, dtype=np.float64)
    b = np.asarray(pose_after, dtype=np.float64)
    if a.shape != (6,) or b.shape != (6,) or not np.isfinite(a).all() or not np.isfinite(b).all():
        return False
    translation_delta = float(np.linalg.norm(a[:3] - b[:3]))
    Ra, _ = cv2.Rodrigues(a[3:6].reshape(3, 1))
    Rb, _ = cv2.Rodrigues(b[3:6].reshape(3, 1))
    relative = Ra.T @ Rb
    cos_angle = float(np.clip((np.trace(relative) - 1.0) * 0.5, -1.0, 1.0))
    rotation_delta = float(np.arccos(cos_angle))
    return translation_delta <= max_translation_m and rotation_delta <= max_rotation_rad


class PickTargetLocalizer:
    def __init__(
        self,
        *,
        min_depth_m: float = 0.34,
        max_depth_m: float = 2.0,
        min_valid_ratio: float = 0.15,
        min_samples: int = 6,
        inner_fraction: float = 0.55,
        max_depth_mad_m: float = 0.030,
        T_tool_camera: Sequence[Sequence[float]] | None = None,
        board_plane_point_base_m: Sequence[float] | None = None,
        board_plane_normal_base: Sequence[float] | None = None,
        piece_top_height_m: float | None = None,
    ):
        self.min_depth_m = float(min_depth_m)
        self.max_depth_m = float(max_depth_m)
        self.min_valid_ratio = float(min_valid_ratio)
        self.min_samples = int(min_samples)
        self.inner_fraction = float(inner_fraction)
        self.max_depth_mad_m = float(max_depth_mad_m)
        self.T_tool_camera = (
            validate_transform(T_tool_camera, "T_tool_camera")
            if T_tool_camera is not None else None
        )
        self.board_plane_point_base_m = board_plane_point_base_m
        self.board_plane_normal_base = board_plane_normal_base
        self.piece_top_height_m = piece_top_height_m

    def estimate(self, detection, camera_frame, camera, tcp_pose_m_rad=None) -> PickTargetEstimate:
        depth = sample_depth_roi(
            camera_frame.depth_m,
            detection.bbox_xyxy,
            min_depth_m=self.min_depth_m,
            max_depth_m=self.max_depth_m,
            min_valid_ratio=self.min_valid_ratio,
            min_samples=self.min_samples,
            inner_fraction=self.inner_fraction,
            max_depth_mad_m=self.max_depth_mad_m,
        )
        u, v = detection.center_uv
        point_camera = None
        point_base = None
        method = "none"
        reason = depth.reason

        if depth.valid and depth.median_m is not None:
            xyz = camera.deproject_pixel(camera_frame, u, v, depth.median_m)
            point_camera = tuple(float(x) for x in xyz)
            method = "aligned_depth"
            reason = "Depth ROI passed robust validity/MAD checks"
        elif (
            self.T_tool_camera is not None
            and tcp_pose_m_rad is not None
            and self.board_plane_point_base_m is not None
            and self.board_plane_normal_base is not None
            and self.piece_top_height_m is not None
        ):
            T_base_tool = tcp_pose_to_transform(tcp_pose_m_rad)
            T_base_camera = base_T_camera(T_base_tool, self.T_tool_camera)
            ray_camera = camera.deproject_pixel(camera_frame, u, v, 1.0)
            normal = np.asarray(self.board_plane_normal_base, dtype=np.float64)
            norm = float(np.linalg.norm(normal))
            if norm <= 1e-9:
                return PickTargetEstimate(False, False, None, None, depth, "none", "Board-plane normal invalid")
            normal /= norm
            top_point = np.asarray(self.board_plane_point_base_m, dtype=np.float64) + normal * float(self.piece_top_height_m)
            point_base = tuple(intersect_camera_ray_with_base_plane(
                ray_camera, T_base_camera, top_point, normal
            ))
            method = "measured_plane_fallback"
            reason = f"Depth invalid ({depth.reason}); used measured board top-plane geometry"
        else:
            return PickTargetEstimate(False, False, None, None, depth, "none",
                                      f"No reliable Depth ({depth.reason}); camera/Base point rejected")

        if point_camera is not None and self.T_tool_camera is not None and tcp_pose_m_rad is not None:
            T_base_tool = tcp_pose_to_transform(tcp_pose_m_rad)
            T_base_camera = base_T_camera(T_base_tool, self.T_tool_camera)
            point_base = tuple(transform_point(T_base_camera, point_camera))

        return PickTargetEstimate(
            success_camera=point_camera is not None,
            success_base=point_base is not None,
            point_camera_m=point_camera,
            point_base_m=point_base,
            depth=depth,
            method=method,
            reason=reason if point_base is None else f"{reason}; Base XYZ derived from measured hand-eye + RTDE TCP",
        )
