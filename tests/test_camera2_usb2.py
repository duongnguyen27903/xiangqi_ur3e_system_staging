import unittest
import numpy as np

from camera2.depth_localizer import sample_depth_roi, aggregate_stable_depth
from camera2.yolo_detector import PieceDetection
from camera2.detection_stabilizer import DetectionStabilizer


class TestUSB2DepthAlgorithms(unittest.TestCase):
    def test_usb2_near_range_depth_accepted_at_640x480_profile(self):
        depth = np.full((480, 640), 0.361, dtype=np.float32)
        result = sample_depth_roi(
            depth, [290, 210, 350, 270], min_depth_m=0.34,
            max_depth_m=1.5, min_valid_ratio=0.20, min_samples=8,
            max_depth_mad_m=0.025,
        )
        self.assertTrue(result.valid, result.reason)
        self.assertAlmostEqual(result.median_m, 0.361, places=3)

    def test_roi_rejects_high_outlier_share(self):
        depth = np.full((100, 100), 0.36, dtype=np.float32)
        depth[46:53, 46:53] = 1.2  # transient background/depth spike within central ROI
        result = sample_depth_roi(
            depth, [20, 20, 80, 80], min_depth_m=0.34,
            max_depth_m=1.5, min_valid_ratio=0.20, min_samples=8,
            max_depth_mad_m=0.025,
        )
        self.assertTrue(result.valid, result.reason)
        self.assertAlmostEqual(result.median_m, 0.36, places=3)

    def test_median_burst_rejects_transient_invalid_and_spike(self):
        frames = [np.full((4, 4), 0.36, np.float32) for _ in range(5)]
        frames[0][1, 1] = 0.9
        frames[1][2, 2] = 0.0
        result = aggregate_stable_depth(frames, min_depth_m=0.34, max_depth_m=1.5, min_frame_support=3)
        self.assertAlmostEqual(float(result[1, 1]), 0.36, places=3)
        self.assertAlmostEqual(float(result[2, 2]), 0.36, places=3)

    def test_insufficient_burst_support_remains_invalid(self):
        frames = [np.zeros((2, 2), np.float32), np.full((2, 2), 0.36, np.float32)]
        result = aggregate_stable_depth(frames, min_depth_m=0.34, max_depth_m=1.5, min_frame_support=2)
        self.assertTrue(np.all(result == 0.0))

    def test_detection_requires_two_consistent_frames(self):
        tracker = DetectionStabilizer(min_hits=2, iou_threshold=0.2)
        det = PieceDetection("red_P", 0.9, (10, 10, 40, 40))
        self.assertEqual(tracker.update([det]), [])
        stable = tracker.update([PieceDetection("red_P", 0.92, (11, 10, 41, 40))])
        self.assertEqual(len(stable), 1)
        self.assertEqual(stable[0].class_name, "red_P")

    def test_position_track_survives_class_flicker(self):
        tracker = DetectionStabilizer(min_hits=2, iou_threshold=0.2)
        tracker.update([PieceDetection("red_P", 0.9, (10, 10, 40, 40))])
        stable = tracker.update([PieceDetection("black_p", 0.9, (10, 10, 40, 40))])
        self.assertEqual(len(stable), 1)
        self.assertEqual(stable[0].class_name, "black_p")


if __name__ == "__main__":
    unittest.main()
