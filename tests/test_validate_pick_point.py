import unittest
from camera2.validate_pick_point import compare_candidate_to_cell
from robot_controller.board_geometry import BoardGeometry


class TestPickPointValidation(unittest.TestCase):
    def setUp(self):
        self.geometry = BoardGeometry.from_calibration({
            "p00_tcp_pose_m_rad": [0.20, 0.20, 0.30, 3.14159, 0, 0],
            "p08_tcp_pose_m_rad": [0.60, 0.20, 0.30, 3.14159, 0, 0],
            "p90_tcp_pose_m_rad": [0.20, 0.65, 0.30, 3.14159, 0, 0],
        })

    def test_candidate_position_matches_cell_without_using_class(self):
        expected = self.geometry.cell_pose(6, 4)
        record = {"candidates": [{
            "candidate_index": 0,
            "class_name": "unknown_piece",
            "detector_source": "circle_fallback",
            "base_xyz_m": [expected[0] + 0.002, expected[1] - 0.001, expected[2] + 0.025],
        }]}
        result = compare_candidate_to_cell(record, self.geometry, 0, 6, 4, 8.0)
        self.assertTrue(result["pass"])
        self.assertAlmostEqual(result["planar_error_mm"], 2.2360679, places=4)

    def test_candidate_outside_cell_tolerance_fails(self):
        expected = self.geometry.cell_pose(6, 4)
        record = {"candidates": [{"base_xyz_m": [expected[0] + 0.02, expected[1], expected[2]]}]}
        result = compare_candidate_to_cell(record, self.geometry, 0, 6, 4, 8.0)
        self.assertFalse(result["pass"])

    def test_no_base_xyz_is_rejected(self):
        with self.assertRaises(ValueError):
            compare_candidate_to_cell({"candidates": [{"base_xyz_m": None}]}, self.geometry, 0, 6, 4)

    def test_single_stable_target_record_is_supported(self):
        expected = self.geometry.cell_pose(2, 7)
        record = {"selected_candidate": {
            "candidate_index": 9,
            "class_name": "unknown_piece",
            "base_xyz_m": [expected[0], expected[1], expected[2] + 0.03],
        }}
        result = compare_candidate_to_cell(record, self.geometry, None, 2, 7)
        self.assertTrue(result["pass"])
        self.assertEqual(result["candidate_index"], 9)


if __name__ == "__main__":
    unittest.main()
