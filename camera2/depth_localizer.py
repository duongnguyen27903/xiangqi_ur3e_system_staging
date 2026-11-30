"""Robust depth ROI sampling and camera/base geometry helpers.

The depth sampler is designed for small circular Xiangqi pieces: it samples the
inner bounding-box region, rejects invalid/out-of-range pixels, removes robust
outliers using MAD, then reports fill ratio and spread. It never fabricates a
3D point when the depth evidence is inadequate.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence
import numpy as np


@dataclass(frozen=True)
class DepthSample:
    valid: bool
    median_m: float | None
    valid_ratio: float
    sample_count: int
    reason: str
    mad_m: float | None = None
    std_m: float | None = None
    roi_pixels: int = 0
    inlier_count: int = 0


def sample_depth_roi(
    depth_m: np.ndarray,
    bbox_xyxy: Sequence[float],
    *,
    inner_fraction: float = 0.45,
    min_depth_m: float = 0.34,
    max_depth_m: float = 2.0,
    min_valid_ratio: float = 0.20,
    min_samples: int = 8,
    max_depth_mad_m: float = 0.025,
) -> DepthSample:
    """Estimate robust range to a piece from the center of its detection box.

    For D455/D455f at 640x480, published Min-Z is 320 mm. The default 340 mm
    threshold deliberately adds a small margin; it is not a universal sensor
    guarantee. Tune it only after measuring actual fill-rate and error.
    """
    invalid = lambda reason, ratio=0.0, n=0, roi=0: DepthSample(
        False, None, float(ratio), int(n), reason, None, None, int(roi), 0
    )
    if depth_m is None or not isinstance(depth_m, np.ndarray) or depth_m.ndim != 2:
        return invalid("depth image is missing or not 2D")
    if len(bbox_xyxy) != 4:
        return invalid("bbox must be [x1,y1,x2,y2]")
    h, w = depth_m.shape
    x1, y1, x2, y2 = [float(v) for v in bbox_xyxy]
    if not np.isfinite([x1, y1, x2, y2]).all() or x2 <= x1 or y2 <= y1:
        return invalid("bbox coordinates are invalid")
    if not (0.1 <= inner_fraction <= 1.0):
        return invalid("inner_fraction must be in [0.1, 1.0]")

    cx, cy = (x1 + x2) * 0.5, (y1 + y2) * 0.5
    half_w = max(1, int(round((x2 - x1) * inner_fraction * 0.5)))
    half_h = max(1, int(round((y2 - y1) * inner_fraction * 0.5)))
    xa, xb = max(0, int(cx) - half_w), min(w, int(cx) + half_w + 1)
    ya, yb = max(0, int(cy) - half_h), min(h, int(cy) + half_h + 1)
    roi = depth_m[ya:yb, xa:xb]
    if roi.size == 0:
        return invalid("bbox ROI falls outside depth image")

    values = roi[np.isfinite(roi) & (roi >= min_depth_m) & (roi <= max_depth_m)]
    valid_ratio = float(values.size / roi.size)
    if values.size < min_samples:
        return invalid("too few valid depth pixels", valid_ratio, values.size, roi.size)
    if valid_ratio < min_valid_ratio:
        return invalid("valid depth coverage is too low", valid_ratio, values.size, roi.size)

    median = float(np.median(values))
    abs_dev = np.abs(values - median)
    mad = float(np.median(abs_dev))
    # MAD=0 is common for quantized/flat patches; retain exact-median pixels
    # plus a small 4 mm tolerance rather than rejecting the entire ROI.
    robust_sigma = 1.4826 * mad
    cutoff = max(0.004, 3.5 * robust_sigma)
    inliers = values[abs_dev <= cutoff]
    if inliers.size < min_samples:
        return DepthSample(False, median, valid_ratio, int(values.size),
                           "too few inliers after robust outlier rejection",
                           mad, float(np.std(values)), int(roi.size), int(inliers.size))

    final_median = float(np.median(inliers))
    final_mad = float(np.median(np.abs(inliers - final_median)))
    spread = float(np.std(inliers))
    if final_mad > max_depth_mad_m:
        return DepthSample(False, final_median, valid_ratio, int(values.size),
                           "depth ROI spread exceeds configured MAD limit",
                           final_mad, spread, int(roi.size), int(inliers.size))
    return DepthSample(True, final_median, valid_ratio, int(values.size), "ok",
                       final_mad, spread, int(roi.size), int(inliers.size))


def aggregate_stable_depth(
    depth_frames: Sequence[np.ndarray],
    *,
    min_depth_m: float = 0.34,
    max_depth_m: float = 2.0,
    min_frame_support: int = 2,
) -> np.ndarray:
    """Pixel-wise median of a short burst captured after the robot has stopped.

    Only valid pixels in the commissioned range participate. Pixels without
    enough frame support remain zero (invalid). Do not use while the camera or
    scene is moving: this is a stationary-pose capture method, not a tracker.
    """
    if not depth_frames:
        raise ValueError("depth_frames must contain at least one frame")
    arrays = [np.asarray(frame, dtype=np.float32) for frame in depth_frames]
    shape = arrays[0].shape
    if len(shape) != 2 or any(a.shape != shape for a in arrays):
        raise ValueError("all depth frames must be same-size 2D arrays")
    stack = np.stack(arrays, axis=0)
    valid = np.isfinite(stack) & (stack >= min_depth_m) & (stack <= max_depth_m)
    support = valid.sum(axis=0)
    # Sorting valid values (invalid -> +inf) avoids NumPy's all-NaN slice
    # warnings for pixels that are invalid in every captured frame.
    ordered = np.sort(np.where(valid, stack, np.inf), axis=0)
    low_index = np.maximum(0, (support - 1) // 2)
    high_index = np.maximum(0, support // 2)
    low = np.take_along_axis(ordered, low_index[None, ...], axis=0)[0]
    high = np.take_along_axis(ordered, high_index[None, ...], axis=0)[0]
    median = (low + high) * 0.5
    median = np.where(support >= min_frame_support, median, 0.0)
    median = np.where(np.isfinite(median), median, 0.0)
    return median.astype(np.float32)


def transform_point(T_target_source: Sequence[Sequence[float]], point_source: Sequence[float]) -> list[float]:
    matrix = np.asarray(T_target_source, dtype=np.float64)
    point = np.asarray(point_source, dtype=np.float64).reshape(-1)
    if matrix.shape != (4, 4) or point.shape != (3,):
        raise ValueError("Expected a 4x4 transform and a 3-value point")
    if not np.isfinite(matrix).all() or not np.isfinite(point).all():
        raise ValueError("Transform or point contains non-finite values")
    result = matrix @ np.array([point[0], point[1], point[2], 1.0])
    if abs(result[3]) < 1e-9:
        raise ValueError("Invalid homogeneous transform result")
    return (result[:3] / result[3]).astype(float).tolist()


def intersect_camera_ray_with_base_plane(
    ray_camera: Sequence[float],
    T_base_camera: Sequence[Sequence[float]],
    plane_point_base_m: Sequence[float],
    plane_normal_base: Sequence[float],
) -> list[float]:
    """Intersect a camera ray with a measured plane in robot-base coordinates."""
    T = np.asarray(T_base_camera, dtype=np.float64)
    ray_c = np.asarray(ray_camera, dtype=np.float64).reshape(3)
    p0 = np.asarray(plane_point_base_m, dtype=np.float64).reshape(3)
    normal = np.asarray(plane_normal_base, dtype=np.float64).reshape(3)
    if T.shape != (4, 4) or not all(np.isfinite(x).all() for x in (T, ray_c, p0, normal)):
        raise ValueError("Invalid transform, ray or plane")
    normal_norm = np.linalg.norm(normal)
    ray_norm = np.linalg.norm(ray_c)
    if normal_norm < 1e-9 or ray_norm < 1e-9:
        raise ValueError("Plane normal and camera ray must be non-zero")
    normal /= normal_norm
    ray_c /= ray_norm
    origin_b = T[:3, 3]
    direction_b = T[:3, :3] @ ray_c
    denom = float(np.dot(normal, direction_b))
    if abs(denom) < 1e-8:
        raise ValueError("Camera ray is parallel to the board plane")
    distance = float(np.dot(normal, p0 - origin_b) / denom)
    if distance <= 0:
        raise ValueError("Board plane lies behind the camera ray")
    return (origin_b + distance * direction_b).astype(float).tolist()
