"""Convert a camera-2 piece detection into a point in UR3e base coordinates.

This is a pure localization stage. It does not call RTDEControl, set gripper I/O,
or issue any robot motion. Its output must still be checked against workspace,
collision clearance, TCP orientation, and the commissioned pick height.
"""
from __future__ import annotations
from dataclasses import dataclass
from typing import Sequence
import numpy as np

from camera2.depth_localizer import sample_depth_roi, transform_point, intersect_camera_ray_with_base_plane
from camera2.transforms import base_T_camera, validate_transform


@dataclass(frozen=True)
class LocalizationResult:
    success: bool
    point_base_m: tuple[float, float, float] | None
    point_camera_m: tuple[float, float, float] | None
    method: str
    confidence: float
    depth_m: float | None
    reason: str


def localize_detection(
    detection,
    camera_frame,
    camera,
    T_base_tool: Sequence[Sequence[float]],
    T_tool_camera: Sequence[Sequence[float]],
    *,
    min_confidence: float = 0.60,
    min_depth_m: float = 0.34,
    max_depth_m: float = 2.0,
    min_depth_valid_ratio: float = 0.20,
    depth_inner_fraction: float = 0.45,
    max_depth_mad_m: float = 0.025,
    board_plane_point_base_m: Sequence[float] | None = None,
    board_plane_normal_base: Sequence[float] | None = None,
    piece_top_height_m: float | None = None,
) -> LocalizationResult:
    confidence = float(detection.confidence)
    if confidence < min_confidence:
        return LocalizationResult(False, None, None, "none", confidence, None,
                                  f"confidence {confidence:.3f} below threshold {min_confidence:.3f}")

    T_base_camera = base_T_camera(T_base_tool, T_tool_camera)
    u, v = detection.center_uv
    sample = sample_depth_roi(
        camera_frame.depth_m,
        detection.bbox_xyxy,
        min_depth_m=min_depth_m,
        max_depth_m=max_depth_m,
        min_valid_ratio=min_depth_valid_ratio,
        inner_fraction=depth_inner_fraction,
        max_depth_mad_m=max_depth_mad_m,
    )
    if sample.valid and sample.median_m is not None:
        p_camera = camera.deproject_pixel(camera_frame, u, v, sample.median_m)
        p_base = transform_point(T_base_camera, p_camera)
        return LocalizationResult(
            True, tuple(p_base), tuple(p_camera), "aligned_depth", confidence,
            sample.median_m, "depth ROI median and RealSense deprojection",
        )

    # D455f is a long-range depth camera. If the arm approaches closer than its
    # commissioned depth threshold, only use plane geometry when the plane and
    # chess-piece top height have been measured. Otherwise fail closed.
    if (board_plane_point_base_m is not None
            and board_plane_normal_base is not None
            and piece_top_height_m is not None):
        normal = np.asarray(board_plane_normal_base, dtype=np.float64)
        norm = float(np.linalg.norm(normal))
        if norm < 1e-9:
            return LocalizationResult(False, None, None, "none", confidence, None,
                                      "board plane normal is invalid")
        normal = normal / norm
        top_plane_point = np.asarray(board_plane_point_base_m, dtype=np.float64) + normal * float(piece_top_height_m)
        ray_camera = camera.deproject_pixel(camera_frame, u, v, 1.0)
        p_base = intersect_camera_ray_with_base_plane(
            ray_camera, T_base_camera, top_plane_point, normal
        )
        return LocalizationResult(
            True, tuple(p_base), None, "measured_plane_fallback", confidence,
            sample.median_m, f"depth unavailable ({sample.reason}); used measured top-plane geometry",
        )

    return LocalizationResult(
        False, None, None, "none", confidence, sample.median_m,
        f"depth localization rejected: {sample.reason}; no complete measured board-plane fallback",
    )
