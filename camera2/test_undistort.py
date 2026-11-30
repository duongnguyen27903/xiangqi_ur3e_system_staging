
import cv2
import json
import numpy as np
import pyrealsense2 as rs
from pathlib import Path

SERIAL = "309622301084"
WIDTH = 640
HEIGHT = 480
FPS = 15

CALIB_FILE = Path(
    "camera2/calibration/d455f_rgb_intrinsics_640x480.json"
)

# 1. Load intrinsic calibration
with open(CALIB_FILE, "r", encoding="utf-8") as f:
    calib = json.load(f)

K = np.array(calib["camera_matrix"], dtype=np.float64)
D = np.array(
    calib["distortion_coefficients"],
    dtype=np.float64
)

print("Loaded calibration:")
print("Camera matrix:\n", K)
print("Distortion:\n", D)

# 2. Find the exact RealSense device
ctx = rs.context()
devices = ctx.query_devices()

found = False

for dev in devices:
    serial = dev.get_info(rs.camera_info.serial_number)

    if serial == SERIAL:
        found = True
        print(
            "Connected:",
            dev.get_info(rs.camera_info.name),
            serial
        )

if not found:
    raise RuntimeError("Khong tim thay RealSense D455F!")

# 3. Start RGB stream from the exact device
pipeline = rs.pipeline()
config = rs.config()

config.enable_device(SERIAL)
config.enable_stream(
    rs.stream.color,
    WIDTH,
    HEIGHT,
    rs.format.bgr8,
    FPS
)

try:
    profile = pipeline.start(config)

    color_profile = (
        profile.get_stream(rs.stream.color)
        .as_video_stream_profile()
    )

    actual_width = color_profile.width()
    actual_height = color_profile.height()
    actual_fps = color_profile.fps()

    print(
        f"RGB stream: {actual_width}x{actual_height}"
        f" @ {actual_fps} FPS"
    )

    if (actual_width, actual_height) != (WIDTH, HEIGHT):
        raise RuntimeError(
            "Resolution khong khop calibration!"
        )

    # 4. Compare original and undistorted images
    new_K, roi = cv2.getOptimalNewCameraMatrix(
        K, D,
        (WIDTH, HEIGHT),
        1,
        (WIDTH, HEIGHT)
    )

    while True:
        frames = pipeline.wait_for_frames()
        color_frame = frames.get_color_frame()

        if not color_frame:
            continue

        frame = np.asanyarray(color_frame.get_data())

        undistorted = cv2.undistort(
            frame, K, D, None, new_K
        )

        combined = np.hstack((frame, undistorted))

        cv2.putText(
            combined, "D455F ORIGINAL",
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7, (0, 255, 0), 2
        )

        cv2.putText(
            combined, "D455F UNDISTORTED",
            (WIDTH + 10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7, (0, 255, 0), 2
        )

        cv2.imshow(
            "D455F Intrinsic Validation",
            combined
        )

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

finally:
    pipeline.stop()
    cv2.destroyAllWindows()
