import unittest
import numpy as np

from camera2.yolo_detector import PieceDetection
from camera2.piece_candidate_detector import CircleCandidate
from camera2.position_first_detector import merge_yolo_and_circle_candidates
from camera2.detection_stabilizer import DetectionStabilizer
from camera2.pick_target_localizer import tcp_pose_to_transform, tcp_poses_close
from camera2.board_target_matcher import match_candidate_to_board_cell
from robot_controller.board_geometry import BoardGeometry


class TestPositionFirstDetection(unittest.TestCase):
    def test_circle_fallback_adds_unclassified_position(self):
        yolo = [PieceDetection("red_general", 0.23, (10, 10, 40, 40), 12, "yolo")]
        circles = [
            CircleCandidate((12, 12, 38, 38), (25.0, 25.0), 13.0),
            CircleCandidate((80, 80, 108, 108), (94.0, 94.0), 14.0),
        ]
        merged = merge_yolo_and_circle_candidates(yolo, circles)
        self.assertEqual(len(merged), 2)
        self.assertEqual(merged[0].source, "yolo+circle")
        self.assertEqual(merged[1].class_name, "unknown_piece")
        self.assertEqual(merged[1].source, "circle_fallback")
        self.assertIsNone(merged[1].piece_code)

    def test_circle_matching_does_not_duplicate_yolo_box(self):
        yolo = [PieceDetection("black_horse", 0.16, (100, 100, 140, 140), 5, "yolo")]
        circles = [CircleCandidate((104, 104, 136, 136), (120.0, 120.0), 16.0)]
        merged = merge_yolo_and_circle_candidates(yolo, circles)
        self.assertEqual(len(merged), 1)
        self.assertEqual(merged[0].source, "yolo+circle")

    def test_stabilizer_tracks_position_when_class_changes(self):
        tracker = DetectionStabilizer(min_hits=2, iou_threshold=0.15)
        first = PieceDetection("black_horse", 0.18, (20, 20, 60, 60), 5, "yolo")
        second = PieceDetection("red_cannon", 0.13, (21, 20, 61, 60), 9, "yolo")
        self.assertEqual(tracker.update([first]), [])
        result = tracker.update([second])
        self.assertEqual(len(result), 1)
        self.assertEqual(result[0].class_name, "red_cannon")

    def test_tcp_pose_to_transform_uses_meters_and_rotvec(self):
        matrix = tcp_pose_to_transform([0.1, -0.2, 0.3, 0, 0, 0])
        self.assertTrue(np.allclose(matrix[:3, 3], [0.1, -0.2, 0.3]))
        self.assertTrue(np.allclose(matrix[:3, :3], np.eye(3)))

    def test_tcp_pose_stability_guard(self):
        a = [0, 0, 0, 0, 0, 0]
        b = [0.0002, 0, 0, 0, 0, 0]
        c = [0.004, 0, 0, 0, 0, 0]
        self.assertTrue(tcp_poses_close(a, b))
        self.assertFalse(tcp_poses_close(a, c))

    def test_board_cell_match_selects_nearest_position_not_piece_class(self):
        cal = {
            "p00_tcp_pose_m_rad": [0.20, 0.20, 0.30, 3.14159, 0, 0],
            "p08_tcp_pose_m_rad": [0.60, 0.20, 0.30, 3.14159, 0, 0],
            "p90_tcp_pose_m_rad": [0.20, 0.65, 0.30, 3.14159, 0, 0],
        }
        geometry = BoardGeometry.from_calibration(cal)
        target = geometry.cell_pose(4, 3)
        candidates = [
            {"candidate_index": 2, "class_name": "unknown_piece", "base_xyz_m": [target[0]+0.002, target[1], 0.36]},
            {"candidate_index": 3, "class_name": "red_pawn", "base_xyz_m": [0.55, 0.55, 0.36]},
        ]
        result = match_candidate_to_board_cell(candidates, geometry, 4, 3)
        self.assertTrue(result.success, result.reason)
        self.assertEqual(result.candidate_index, 2)

    def test_board_cell_match_rejects_candidates_outside_cell_tolerance(self):
        cal = {
            "p00_tcp_pose_m_rad": [0.20, 0.20, 0.30, 3.14159, 0, 0],
            "p08_tcp_pose_m_rad": [0.60, 0.20, 0.30, 3.14159, 0, 0],
            "p90_tcp_pose_m_rad": [0.20, 0.65, 0.30, 3.14159, 0, 0],
        }
        geometry = BoardGeometry.from_calibration(cal)
        result = match_candidate_to_board_cell(
            [{"candidate_index": 0, "base_xyz_m": [0.95, 0.95, 0.36]}], geometry, 4, 3
        )
        self.assertFalse(result.success)


if __name__ == "__main__":
    unittest.main()
