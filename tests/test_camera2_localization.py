import unittest
import numpy as np

from camera2.depth_localizer import sample_depth_roi, transform_point, intersect_camera_ray_with_base_plane
from camera2.transforms import base_T_camera, validate_transform


class TestCamera2Localization(unittest.TestCase):
    def test_depth_roi_median(self):
        depth = np.full((100, 100), 0.80, dtype=np.float32)
        depth[45:55, 45:55] = 0.82
        result = sample_depth_roi(depth, [30, 30, 70, 70], min_depth_m=0.50, min_samples=5)
        self.assertTrue(result.valid, result.reason)
        self.assertAlmostEqual(result.median_m, 0.80, places=3)

    def test_depth_rejects_below_minimum(self):
        depth = np.full((100, 100), 0.30, dtype=np.float32)
        result = sample_depth_roi(depth, [20, 20, 80, 80], min_depth_m=0.52, min_samples=5)
        self.assertFalse(result.valid)

    def test_transform_point(self):
        T = np.eye(4)
        T[:3, 3] = [0.1, 0.2, 0.3]
        point = transform_point(T, [1, 2, 3])
        self.assertEqual(point, [1.1, 2.2, 3.3])

    def test_compose_tool_camera(self):
        T_base_tool = np.eye(4)
        T_base_tool[:3, 3] = [1, 0, 0]
        T_tool_camera = np.eye(4)
        T_tool_camera[:3, 3] = [0, 2, 0]
        result = base_T_camera(T_base_tool, T_tool_camera)
        np.testing.assert_allclose(result[:3, 3], [1, 2, 0])

    def test_ray_plane_intersection(self):
        T = np.eye(4)
        T[:3, 3] = [0, 0, 1]
        point = intersect_camera_ray_with_base_plane(
            [0, 0, -1], T, [0, 0, 0], [0, 0, 1]
        )
        np.testing.assert_allclose(point, [0, 0, 0])

    def test_invalid_transform_rejected(self):
        T = np.eye(4)
        T[0, 0] = 2
        with self.assertRaises(ValueError):
            validate_transform(T)


if __name__ == "__main__":
    unittest.main()
