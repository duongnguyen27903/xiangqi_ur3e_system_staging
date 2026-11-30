import unittest
import cv2
import numpy as np

from camera2.handeye_calibration import evaluate_handeye_consistency


def _pose_to_matrix(pose):
    R, _ = cv2.Rodrigues(np.asarray(pose[3:6], dtype=np.float64).reshape(3, 1))
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(pose[:3], dtype=np.float64)
    return T


def _matrix_to_pose(T):
    rvec, _ = cv2.Rodrigues(T[:3, :3])
    return [*T[:3, 3].tolist(), *rvec.reshape(3).tolist()]


class TestHandEyeConsistency(unittest.TestCase):
    def make_samples(self):
        rng = np.random.default_rng(7)
        T_tool_camera = np.eye(4)
        T_tool_camera[:3, :3], _ = cv2.Rodrigues(np.array([0.12, -0.08, 0.04], dtype=float))
        T_tool_camera[:3, 3] = [0.035, -0.018, 0.092]
        T_base_target = np.eye(4)
        T_base_target[:3, :3], _ = cv2.Rodrigues(np.array([3.10, 0.02, -0.04], dtype=float))
        T_base_target[:3, 3] = [0.42, -0.16, 0.025]
        samples = []
        for _ in range(14):
            tcp_pose = [
                float(rng.uniform(0.2, 0.55)),
                float(rng.uniform(-0.45, -0.1)),
                float(rng.uniform(0.28, 0.55)),
                *rng.uniform(-2.9, 2.9, size=3).tolist(),
            ]
            T_base_tool = _pose_to_matrix(tcp_pose)
            T_camera_target = np.linalg.inv(T_base_tool @ T_tool_camera) @ T_base_target
            samples.append({
                "tcp_pose_m_rad": tcp_pose,
                "R_target_camera": T_camera_target[:3, :3].tolist(),
                "t_target_camera_m": T_camera_target[:3, 3].tolist(),
                "reprojection_rmse_px": 0.4,
            })
        return samples, T_tool_camera

    def test_consistent_fixed_target_passes(self):
        samples, transform = self.make_samples()
        result = evaluate_handeye_consistency(samples, transform)
        self.assertTrue(result["within_consistency_gates"], result)
        self.assertLess(result["target_translation_rms_mm"], 1e-6)
        self.assertLess(result["target_rotation_rms_deg"], 1e-5)

    def test_bad_transform_fails_fixed_target_consistency(self):
        samples, transform = self.make_samples()
        bad = transform.copy()
        bad[0, 3] += 0.020
        result = evaluate_handeye_consistency(samples, bad)
        self.assertFalse(result["within_consistency_gates"])

    def test_requires_at_least_twelve_samples(self):
        samples, transform = self.make_samples()
        with self.assertRaises(ValueError):
            evaluate_handeye_consistency(samples[:11], transform)


if __name__ == "__main__":
    unittest.main()
