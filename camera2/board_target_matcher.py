"""Match a Camera-2 Base-frame candidate to a Camera-1 Xiangqi source square.

This is the coarse-to-fine bridge: Camera 1 supplies (row, col), calibrated
BoardGeometry predicts that cell's Base-frame center, and Camera 2 supplies
measured candidate XYZ. Selection is position-first; class labels are metadata.
No motion command is issued here.
"""
from __future__ import annotations
from dataclasses import dataclass
from math import hypot
from typing import Iterable


@dataclass(frozen=True)
class BoardTargetMatch:
    success: bool
    candidate_index: int | None
    distance_xy_m: float | None
    tolerance_m: float
    reason: str


def match_candidate_to_board_cell(
    candidate_records: Iterable[dict],
    board_geometry,
    row: int,
    col: int,
    *,
    max_pitch_fraction: float = 0.45,
    ambiguity_margin_m: float = 0.003,
) -> BoardTargetMatch:
    """Choose the nearest localized piece candidate to a calibrated board cell.

    Candidate records are the dictionaries written by yolo_viewer.py. Only
    records with non-null `base_xyz_m` are considered. The XY threshold is
    derived from measured row/column pitch, not a guessed board dimension.
    """
    if not 0.1 <= float(max_pitch_fraction) <= 0.5:
        raise ValueError("max_pitch_fraction must be between 0.1 and 0.5")
    expected_pose = board_geometry.cell_pose(int(row), int(col), normal_offset_m=0.0)
    expected_x, expected_y = float(expected_pose[0]), float(expected_pose[1])
    col_pitch = sum(v * v for v in board_geometry.col_step) ** 0.5
    row_pitch = sum(v * v for v in board_geometry.row_step) ** 0.5
    tolerance = min(col_pitch, row_pitch) * float(max_pitch_fraction)

    ranked = []
    for record in candidate_records:
        point = record.get("base_xyz_m")
        if not isinstance(point, (list, tuple)) or len(point) != 3:
            continue
        try:
            distance = hypot(float(point[0]) - expected_x, float(point[1]) - expected_y)
        except (TypeError, ValueError):
            continue
        ranked.append((distance, int(record.get("candidate_index", -1))))
    ranked.sort()
    if not ranked:
        return BoardTargetMatch(False, None, None, tolerance,
                                "No candidate has a valid Base-frame XYZ; hand-eye/RTDE/depth may be unavailable")
    best_distance, best_index = ranked[0]
    if best_distance > tolerance:
        return BoardTargetMatch(False, None, best_distance, tolerance,
                                f"Nearest candidate is {best_distance:.4f}m from cell; exceeds {tolerance:.4f}m gate")
    if len(ranked) > 1 and (ranked[1][0] - best_distance) < float(ambiguity_margin_m):
        return BoardTargetMatch(False, None, best_distance, tolerance,
                                "Two candidates are too close to distinguish confidently for this board cell")
    return BoardTargetMatch(True, best_index, best_distance, tolerance,
                            "Nearest Base-frame position matches calibrated source cell; verify visually before pick")
