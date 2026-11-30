"""Compare a saved Camera-2 Base XYZ candidate with a calibrated board cell.

This is a measurement/validation utility only. It does not send any robot,
gripper, Dashboard or I/O command.
"""
from __future__ import annotations
import argparse
import json
from math import hypot
from pathlib import Path

import yaml

from robot_controller.board_geometry import BoardGeometry


def compare_candidate_to_cell(record: dict, board_geometry: BoardGeometry,
                               candidate_index: int | None, row: int, col: int,
                               tolerance_mm: float = 8.0) -> dict:
    candidates = record.get("candidates")
    if isinstance(candidates, list):
        if candidate_index is None:
            raise ValueError("Provide --candidate-index for a full pick_targets snapshot")
        if not 0 <= int(candidate_index) < len(candidates):
            raise IndexError(f"candidate_index {candidate_index} outside 0..{len(candidates)-1}")
        candidate = candidates[int(candidate_index)]
        resolved_index = int(candidate_index)
    elif isinstance(record.get("selected_candidate"), dict):
        candidate = record["selected_candidate"]
        resolved_index = int(candidate.get("candidate_index", 0))
        if candidate_index is not None and int(candidate_index) != resolved_index:
            raise ValueError(f"This stable-target file contains candidate #{resolved_index}, not #{candidate_index}")
    else:
        raise ValueError("Snapshot must contain candidates[] or selected_candidate")
    point = candidate.get("base_xyz_m")
    if not isinstance(point, (list, tuple)) or len(point) != 3:
        raise ValueError("Selected candidate has no Base XYZ; complete Hand-Eye and stable RTDE TCP first")
    expected_pose = board_geometry.cell_pose(int(row), int(col), normal_offset_m=0.0)
    dx = float(point[0]) - float(expected_pose[0])
    dy = float(point[1]) - float(expected_pose[1])
    error_mm = hypot(dx, dy) * 1000.0
    threshold = float(tolerance_mm)
    return {
        "candidate_index": resolved_index,
        "candidate_class": candidate.get("class_name", "unknown"),
        "candidate_source": candidate.get("detector_source", "unknown"),
        "board_cell": {"row": int(row), "col": int(col)},
        "detected_base_xyz_m": [float(v) for v in point],
        "expected_cell_tcp_pose_m_rad": expected_pose,
        "delta_xy_mm": [dx * 1000.0, dy * 1000.0],
        "planar_error_mm": error_mm,
        "tolerance_mm": threshold,
        "pass": error_mm <= threshold,
        "note": "XY-only comparison: candidate is expected at the Xiangqi grid intersection; Z is not gated because piece-top height differs from the board plane.",
        "robot_commands_sent": False,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Validate a saved Camera-2 Base XYZ against a known Xiangqi board cell")
    parser.add_argument("--record", default="camera2/captures/pick_targets_latest.json")
    parser.add_argument("--robot-config", default="config/ur3e_real.yaml")
    parser.add_argument("--candidate-index", type=int, default=None,
                        help="Required for pick_targets_latest.json; optional for selected_target_stable_*.json")
    parser.add_argument("--row", type=int, required=True)
    parser.add_argument("--col", type=int, required=True)
    parser.add_argument("--tolerance-mm", type=float, default=8.0)
    parser.add_argument("--output", default=None)
    args = parser.parse_args()

    record = json.loads(Path(args.record).read_text(encoding="utf-8"))
    config = yaml.safe_load(Path(args.robot_config).read_text(encoding="utf-8")) or {}
    calibration = config.get("calibration", {}) or {}
    geometry = BoardGeometry.from_calibration(calibration, int(calibration.get("normal_sign", 1)))
    result = compare_candidate_to_cell(
        record, geometry, args.candidate_index, args.row, args.col, args.tolerance_mm
    )
    rendered = json.dumps(result, indent=2, ensure_ascii=False)
    print(rendered)
    if args.output:
        Path(args.output).write_text(rendered, encoding="utf-8")
    if not result["pass"]:
        print("FAIL: planar position error exceeds tolerance. Check camera pose, TCP, Hand-Eye, Board Geometry and candidate selection.")
        return 2
    print("PASS: planar point is within the configured validation tolerance. This does not authorize robot motion.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
