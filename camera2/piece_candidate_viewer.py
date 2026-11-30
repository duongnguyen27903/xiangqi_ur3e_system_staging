"""Show classical round-piece proposals for inspection/data collection only."""
from __future__ import annotations
import argparse
from pathlib import Path
import cv2
import yaml

from camera2.realsense_d455f import RealSenseD455f
from camera2.piece_candidate_detector import PieceCandidateDetector


def main():
    parser = argparse.ArgumentParser(description="D455f round-piece candidate preview (not robot-ready)")
    parser.add_argument("--config", default="config/camera2_d455f.yaml")
    parser.add_argument("--min-radius", type=int, default=12)
    parser.add_argument("--max-radius", type=int, default=22)
    parser.add_argument("--param2", type=float, default=32)
    args = parser.parse_args()
    cfg_path = Path(args.config)
    cfg = yaml.safe_load(cfg_path.read_text(encoding="utf-8")) or {}
    depth_cfg = cfg.get("depth", {})
    cam_cfg = dict(cfg.get("camera", {}))
    cam_cfg["spatial_filter"] = depth_cfg.get("spatial_filter", {})
    camera = RealSenseD455f(cam_cfg)
    detector = PieceCandidateDetector(args.min_radius, args.max_radius, param2=args.param2)
    try:
        info = camera.start()
        print("Candidate viewer only; no classifier, no robot or gripper commands.")
        print(info)
        while True:
            frame = camera.get_frame()
            image = frame.color_bgr.copy()
            candidates = detector.detect(frame.color_bgr)
            for idx, c in enumerate(candidates):
                x1, y1, x2, y2 = c.bbox_xyxy
                cv2.rectangle(image, (x1, y1), (x2, y2), (0, 220, 80), 2)
                cv2.circle(image, tuple(int(round(v)) for v in c.center_uv), 3, (0, 0, 255), -1)
                cv2.putText(image, f"candidate {idx+1}", (x1, max(18, y1-5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 220, 80), 1)
            cv2.putText(image, f"circle candidates={len(candidates)} | review before labeling",
                        (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1)
            cv2.imshow("D455f - Piece candidates (NOT semantic detection)", image)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
    finally:
        camera.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
