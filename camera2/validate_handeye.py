"""Validate a saved eye-in-hand matrix against fixed-checkerboard sample consistency."""
from __future__ import annotations
import argparse
import json
from pathlib import Path
import sys
import numpy as np

from camera2.handeye_calibration import evaluate_handeye_consistency


def main() -> int:
    parser = argparse.ArgumentParser(description="Read-only validation of hand-eye calibration samples")
    parser.add_argument("--samples", default="camera2/calibration/handeye_samples.json")
    parser.add_argument("--handeye", default="config/handeye_calibration_d455f.json")
    parser.add_argument("--max-translation-rms-mm", type=float, default=5.0)
    parser.add_argument("--max-rotation-rms-deg", type=float, default=2.0)
    args = parser.parse_args()

    samples_path = Path(args.samples)
    handeye_path = Path(args.handeye)
    samples = json.loads(samples_path.read_text(encoding="utf-8"))
    payload = json.loads(handeye_path.read_text(encoding="utf-8"))
    if payload.get("transform_name") != "T_tool_camera":
        raise SystemExit("Hand-eye file must declare transform_name='T_tool_camera'")
    result = evaluate_handeye_consistency(
        samples,
        payload.get("matrix"),
        max_translation_rms_m=float(args.max_translation_rms_mm) / 1000.0,
        max_rotation_rms_rad=float(np.deg2rad(args.max_rotation_rms_deg)),
    )
    print(json.dumps(result, indent=2))
    if not result["within_consistency_gates"]:
        print("FAIL: recalibrate; do not use this matrix for physical pick planning.")
        return 2
    print("PASS: internal multi-pose consistency. Independent known-point validation is still required.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
