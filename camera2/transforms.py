"""Rigid transform helpers for Eye-in-Hand camera localization."""
from __future__ import annotations
import numpy as np


def validate_transform(T, name: str = "transform", atol: float = 2e-2) -> np.ndarray:
    matrix = np.asarray(T, dtype=np.float64)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError(f"{name} must be a finite 4x4 matrix")
    if not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-6):
        raise ValueError(f"{name} has invalid homogeneous last row")
    R = matrix[:3, :3]
    if not np.allclose(R.T @ R, np.eye(3), atol=atol):
        raise ValueError(f"{name} rotation is not orthonormal")
    if not np.isclose(np.linalg.det(R), 1.0, atol=atol):
        raise ValueError(f"{name} rotation determinant must be +1")
    return matrix


def base_T_camera(base_T_tool, tool_T_camera) -> np.ndarray:
    """Compose ^base T_tool and ^tool T_camera => ^base T_camera."""
    return validate_transform(base_T_tool, "base_T_tool") @ validate_transform(tool_T_camera, "tool_T_camera")
