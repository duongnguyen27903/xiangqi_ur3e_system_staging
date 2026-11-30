"""Live RGB + aligned depth viewer for Intel RealSense D455f.

Keys: q = quit, s = save paired RGB/depth/metadata sample.
No UR3e commands are issued by this program.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from datetime import datetime

import cv2
import numpy as np
import yaml

from camera2.realsense_d455f import RealSenseD455f
from camera2.depth_localizer import sample_depth_roi


def _intrinsics_to_dict(intr):
    return {
        "width": int(intr.width), "height": int(intr.height),
        "fx": float(intr.fx), "fy": float(intr.fy),
        "ppx": float(intr.ppx), "ppy": float(intr.ppy),
        "model": str(intr.model),
        "coeffs": [float(v) for v in intr.coeffs],
    }


def main():
    parser = argparse.ArgumentParser(description="RealSense D455f RGB/depth preview")
    parser.add_argument("--config", default="config/camera2_d455f.yaml")
    parser.add_argument("--save-dir", default="camera2/captures")
    args = parser.parse_args()

    config_path = Path(args.config)
    if not config_path.exists():
        example = Path("config/camera2_d455f.example.yaml")
        if example.exists():
            config_path = example
        else:
            raise SystemExit(f"Missing camera config: {config_path}")
    config = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    capture_dir = Path(args.save_dir)
    capture_dir.mkdir(parents=True, exist_ok=True)

    depth_cfg = config.get("depth", {})
    camera_cfg = dict(config.get("camera", {}))
    camera_cfg["spatial_filter"] = depth_cfg.get("spatial_filter", {})
    camera = RealSenseD455f(camera_cfg)
    try:
        info = camera.start()
        print("RealSense camera:")
        print(json.dumps(info, indent=2, ensure_ascii=False))
        print("Keys: q = quit; s = save RGB + aligned depth + metadata; t = capture stable 5-frame depth burst")

        while True:
            frame = camera.get_frame()
            depth_min = float(depth_cfg.get("min_m", 0.34))
            depth_max = float(depth_cfg.get("display_max_m", 1.5))
            depth_valid = (frame.depth_m >= depth_min) & (frame.depth_m <= depth_max)
            depth_vis = np.zeros((*frame.depth_m.shape, 3), dtype=np.uint8)
            if np.any(depth_valid):
                depth_scaled = np.clip((frame.depth_m - depth_min) / max(0.01, depth_max - depth_min) * 255.0, 0, 255).astype(np.uint8)
                depth_vis = cv2.applyColorMap(255 - depth_scaled, cv2.COLORMAP_TURBO)
                depth_vis[~depth_valid] = 0

            h, w = frame.depth_m.shape
            center_box = [w * 0.40, h * 0.40, w * 0.60, h * 0.60]
            center = sample_depth_roi(
                frame.depth_m, center_box,
                inner_fraction=1.0,
                min_depth_m=float(depth_cfg.get("min_m", 0.34)),
                max_depth_m=float(depth_cfg.get("max_m", 2.0)),
                min_valid_ratio=0.05,
                min_samples=5,
                max_depth_mad_m=float(depth_cfg.get("max_depth_mad_m", 0.025)),
            )
            global_ratio = float(depth_valid.mean())
            cv2.putText(frame.color_bgr, f"D455f USB2 | {frame.frame_number} | 640x480@15", (12, 26),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
            cv2.rectangle(frame.color_bgr, (int(w*.40), int(h*.40)), (int(w*.60), int(h*.60)), (0, 220, 255), 1)
            text = (f"Center ROI: {center.median_m:.3f}m | MAD {center.mad_m:.3f}m" if center.valid
                    else f"Center ROI: INVALID ({center.reason})")
            cv2.putText(depth_vis, text, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.48,
                        (255, 255, 255), 2)
            cv2.putText(depth_vis, f"Valid pixels in range: {global_ratio*100:.1f}% | min {depth_min:.2f}m",
                        (12, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 2)
            cv2.imshow("Camera 2 - RGB", frame.color_bgr)
            cv2.imshow("Camera 2 - Aligned Depth", depth_vis)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q") or key == 27:
                break
            if key == ord("t"):
                stable = camera.get_stable_frame(
                    settle_frames=int(depth_cfg.get("stable_capture", {}).get("settle_frames", 2)),
                    sample_frames=int(depth_cfg.get("stable_capture", {}).get("sample_frames", 5)),
                    min_depth_m=float(depth_cfg.get("min_m", 0.34)),
                    max_depth_m=float(depth_cfg.get("max_m", 2.0)),
                )
                stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                stable_depth_path = capture_dir / f"{stamp}_stable_depth_mm.png"
                cv2.imwrite(str(stable_depth_path), np.clip(stable.depth_m * 1000.0, 0, 65535).astype(np.uint16))
                print(f"Saved stable {depth_cfg.get('stable_capture', {}).get('sample_frames', 5)}-frame depth: {stable_depth_path}")
            if key == ord("s"):
                stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                rgb_path = capture_dir / f"{stamp}_rgb.png"
                depth_path = capture_dir / f"{stamp}_depth_mm.png"
                meta_path = capture_dir / f"{stamp}_metadata.json"
                cv2.imwrite(str(rgb_path), frame.color_bgr)
                depth_mm = np.clip(frame.depth_m * 1000.0, 0, 65535).astype(np.uint16)
                cv2.imwrite(str(depth_path), depth_mm)
                metadata = {
                    "camera": info,
                    "frame_number": frame.frame_number,
                    "timestamp_ms": frame.timestamp_ms,
                    "intrinsics_color_aligned": _intrinsics_to_dict(frame.intrinsics),
                    "depth_scale_m_per_unit": camera.depth_scale,
                    "depth_valid_ratio_in_display_range": global_ratio,
                    "center_roi_depth_m": center.median_m,
                    "center_roi_mad_m": center.mad_m,
                    "depth_file_encoding": "uint16 millimetres; 0 means invalid",
                }
                meta_path.write_text(json.dumps(metadata, indent=2), encoding="utf-8")
                print(f"Saved: {rgb_path}, {depth_path}, {meta_path}")
    finally:
        camera.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
