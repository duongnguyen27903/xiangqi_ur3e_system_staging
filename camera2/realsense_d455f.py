"""Intel RealSense D455f capture using librealsense / pyrealsense2.

This module is deliberately independent from app.py and the fixed iVCam camera.
It captures color and depth, aligns depth to color, and exposes the exact color
intrinsics required for pixel-to-3D deprojection.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any
import numpy as np


class RealSenseUnavailable(RuntimeError):
    pass


@dataclass
class CameraFrame:
    color_bgr: np.ndarray
    depth_m: np.ndarray
    intrinsics: Any  # rs.intrinsics for the aligned color/depth pixel grid
    depth_frame: Any  # keep SDK frame alive for point deprojection
    frame_number: int
    timestamp_ms: float


class RealSenseD455f:
    def __init__(self, config: dict | None = None):
        self.config = config or {}
        self.rs = None
        self.pipeline = None
        self.profile = None
        self.align = None
        self.device = None
        self.depth_scale = None
        self.spatial_filter = None
        self.device_info: dict[str, str] = {}
        self._started = False

    @staticmethod
    def _import_rs():
        try:
            import pyrealsense2 as rs
            return rs
        except Exception as exc:  # pragma: no cover - depends on hardware environment
            raise RealSenseUnavailable(
                "Không import được pyrealsense2. Hãy cài requirements-camera2.txt "
                "bằng đúng Python đang chạy ứng dụng."
            ) from exc

    @classmethod
    def enumerate_devices(cls) -> list[dict[str, str]]:
        rs = cls._import_rs()
        result: list[dict[str, str]] = []
        context = rs.context()
        for device in context.query_devices():
            item: dict[str, str] = {}
            for key, enum_name in (
                ("name", "name"),
                ("serial", "serial_number"),
                ("product_id", "product_id"),
                ("firmware", "firmware_version"),
                ("usb_type", "usb_type_descriptor"),
            ):
                try:
                    item[key] = str(device.get_info(getattr(rs.camera_info, enum_name)))
                except Exception:
                    item[key] = "unknown"
            result.append(item)
        return result

    @staticmethod
    def _is_d455f(info: dict[str, str]) -> bool:
        name = info.get("name", "").lower()
        product_id = info.get("product_id", "").lower()
        return "455f" in name or product_id == "0b5c"

    def start(self) -> dict[str, str]:
        if self._started:
            return self.device_info

        rs = self._import_rs()
        devices = self.enumerate_devices()
        if not devices:
            raise RealSenseUnavailable(
                "Không tìm thấy camera RealSense. Kiểm tra cáp USB, nguồn và RealSense Viewer."
            )

        wanted_serial = str(self.config.get("serial", "") or "").strip()
        candidates = [d for d in devices if self._is_d455f(d)]
        if wanted_serial:
            candidates = [d for d in candidates if d.get("serial") == wanted_serial]
        if not candidates:
            raise RealSenseUnavailable(
                "Không tìm thấy Intel RealSense D455f phù hợp. Thiết bị hiện có: "
                + repr(devices)
            )
        if len(candidates) > 1:
            raise RealSenseUnavailable(
                "Có nhiều D455f nhưng config.serial chưa được chỉ định. "
                "Hãy đặt serial trong config/camera2_d455f.yaml."
            )

        chosen = candidates[0]
        pipeline = rs.pipeline()
        cfg = rs.config()
        cfg.enable_device(chosen["serial"])

        width = int(self.config.get("width", 640))
        height = int(self.config.get("height", 480))
        usb2_mode = bool(self.config.get("usb2_mode", False))
        requested_fps = int(self.config.get("fps", 15 if usb2_mode else 30))
        depth_fps = int(self.config.get("depth_fps", requested_fps))
        color_fps = int(self.config.get("color_fps", requested_fps))
        usb_type = str(chosen.get("usb_type", "unknown"))
        is_usb2 = usb_type.startswith("2") or usb2_mode
        if is_usb2:
            # Conservative paired stream. The D400 family datasheet lists
            # 640x480 depth at 15 FPS as a supported simultaneous USB 2.0 mode.
            # Keeping color at the same rate avoids time-skew while the arm is
            # stationary for close-up localization.
            depth_fps = min(depth_fps, 15)
            color_fps = min(color_fps, 15)

        cfg.enable_stream(rs.stream.depth, width, height, rs.format.z16, depth_fps)
        cfg.enable_stream(rs.stream.color, width, height, rs.format.bgr8, color_fps)

        try:
            profile = pipeline.start(cfg)
        except Exception as exc:
            raise RealSenseUnavailable(
                f"Không mở được profile RGB/depth {width}x{height}; "
                f"depth={depth_fps} FPS, color={color_fps} FPS. "
                "Với USB 2.x hãy dùng 640x480@15 cho cả hai stream; đóng RealSense Viewer "
                "và các ứng dụng đang chiếm camera trước khi thử lại. "
                f"Chi tiết SDK: {exc}"
            ) from exc

        device = profile.get_device()
        try:
            depth_sensor = device.first_depth_sensor()
            depth_scale = float(depth_sensor.get_depth_scale())
        except Exception as exc:
            pipeline.stop()
            raise RealSenseUnavailable(f"Không đọc được depth scale: {exc}") from exc

        self.rs = rs
        self.pipeline = pipeline
        self.profile = profile
        self.device = device
        self.align = rs.align(rs.stream.color)
        self.depth_scale = depth_scale
        self.spatial_filter = None
        filter_cfg = self.config.get("spatial_filter", {}) or {}
        if bool(filter_cfg.get("enabled", True)):
            try:
                spatial = rs.spatial_filter()
                spatial.set_option(rs.option.filter_magnitude, float(filter_cfg.get("magnitude", 2)))
                spatial.set_option(rs.option.filter_smooth_alpha, float(filter_cfg.get("smooth_alpha", 0.55)))
                spatial.set_option(rs.option.filter_smooth_delta, float(filter_cfg.get("smooth_delta", 20)))
                spatial.set_option(rs.option.holes_fill, float(filter_cfg.get("hole_filling", 0)))
                self.spatial_filter = spatial
            except Exception as exc:
                pipeline.stop()
                raise RealSenseUnavailable(f"Không cấu hình được spatial depth filter: {exc}") from exc
        self.device_info = chosen | {
            "depth_scale_m_per_unit": str(depth_scale),
            "active_depth_profile": f"{width}x{height}@{depth_fps}",
            "active_color_profile": f"{width}x{height}@{color_fps}",
            "usb2_conservative_mode": str(is_usb2),
            "depth_spatial_filter": str(self.spatial_filter is not None),
        }
        self._started = True
        return self.device_info

    def get_frame(self, timeout_ms: int = 5000) -> CameraFrame:
        if not self._started:
            raise RealSenseUnavailable("Camera chưa start().")
        frames = self.pipeline.wait_for_frames(timeout_ms)
        aligned = self.align.process(frames)
        depth_frame = aligned.get_depth_frame()
        color_frame = aligned.get_color_frame()
        if not depth_frame or not color_frame:
            raise RealSenseUnavailable("Frame RGB hoặc depth bị thiếu; thử đọc lại frame.")
        if self.spatial_filter is not None:
            depth_frame = self.spatial_filter.process(depth_frame)

        color = np.asanyarray(color_frame.get_data())
        raw_depth = np.asanyarray(depth_frame.get_data())
        depth_m = raw_depth.astype(np.float32) * float(self.depth_scale)
        depth_m[raw_depth == 0] = 0.0
        intrinsics = color_frame.profile.as_video_stream_profile().get_intrinsics()
        return CameraFrame(
            color_bgr=color,
            depth_m=depth_m,
            intrinsics=intrinsics,
            depth_frame=depth_frame,
            frame_number=int(frames.get_frame_number()),
            timestamp_ms=float(frames.get_timestamp()),
        )

    def get_stable_frame(
        self,
        *,
        settle_frames: int = 2,
        sample_frames: int = 5,
        min_depth_m: float = 0.34,
        max_depth_m: float = 2.0,
        min_frame_support: int = 2,
    ) -> CameraFrame:
        """Capture a short depth burst after the robot has stopped.

        Discards initial frames, then computes a per-pixel median across a
        stationary burst. This reduces speckle without carrying temporal
        history across robot movements. It must only be called after motion
        is complete and the tool/camera have settled.
        """
        if sample_frames < 1 or settle_frames < 0:
            raise ValueError("sample_frames must be >=1 and settle_frames >=0")
        for _ in range(settle_frames):
            self.get_frame()
        frames = [self.get_frame() for _ in range(sample_frames)]
        from camera2.depth_localizer import aggregate_stable_depth
        stable_depth = aggregate_stable_depth(
            [item.depth_m for item in frames],
            min_depth_m=min_depth_m,
            max_depth_m=max_depth_m,
            min_frame_support=min_frame_support,
        )
        latest = frames[-1]
        return CameraFrame(
            color_bgr=latest.color_bgr,
            depth_m=stable_depth,
            intrinsics=latest.intrinsics,
            depth_frame=latest.depth_frame,
            frame_number=latest.frame_number,
            timestamp_ms=latest.timestamp_ms,
        )

    def deproject_pixel(self, frame: CameraFrame, u: float, v: float, depth_m: float) -> list[float]:
        """Deproject an aligned color pixel using the RealSense distortion model."""
        if not self._started or self.rs is None:
            raise RealSenseUnavailable("Camera chưa được khởi tạo.")
        point = self.rs.rs2_deproject_pixel_to_point(
            frame.intrinsics, [float(u), float(v)], float(depth_m)
        )
        return [float(point[0]), float(point[1]), float(point[2])]

    def close(self) -> None:
        if self._started and self.pipeline is not None:
            try:
                self.pipeline.stop()
            finally:
                self._started = False
                self.pipeline = None
                self.profile = None
                self.device = None
                self.align = None
                self.spatial_filter = None
                self.rs = None

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
