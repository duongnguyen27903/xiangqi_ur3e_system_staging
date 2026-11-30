"""Position-first hybrid detector: low-threshold YOLO + circular proposals.

YOLO class identity is advisory. Circle proposals fill likely missed piece
positions and are explicitly marked as unclassified; they are not silently
promoted to confirmed pieces.
"""
from __future__ import annotations
from dataclasses import replace
from typing import Iterable

from camera2.yolo_detector import PieceDetection, YoloPieceDetector
from camera2.piece_candidate_detector import PieceCandidateDetector


def _center_distance(a, b) -> float:
    ax, ay = a
    bx, by = b
    return ((ax - bx) ** 2 + (ay - by) ** 2) ** 0.5


def merge_yolo_and_circle_candidates(
    yolo_detections: Iterable[PieceDetection],
    circle_candidates,
) -> list[PieceDetection]:
    """Merge circle proposals into YOLO boxes without creating duplicates."""
    yolo = list(yolo_detections)
    output = list(yolo)
    matched_yolo: set[int] = set()

    for circle in circle_candidates:
        best_index = None
        best_distance = float("inf")
        match_radius = max(10.0, float(circle.radius_px) * 0.85)
        for index, detection in enumerate(yolo):
            distance = _center_distance(circle.center_uv, detection.center_uv)
            if distance <= match_radius and distance < best_distance:
                best_index, best_distance = index, distance
        if best_index is not None:
            if best_index not in matched_yolo:
                output[best_index] = replace(yolo[best_index], source="yolo+circle")
                matched_yolo.add(best_index)
            continue

        # Position candidate only. Confidence is intentionally 0.0 because a
        # Hough circle is not a semantic YOLO confidence score.
        output.append(PieceDetection(
            class_name="unknown_piece",
            confidence=0.0,
            bbox_xyxy=tuple(float(v) for v in circle.bbox_xyxy),
            class_id=-1,
            source="circle_fallback",
        ))

    return output


class PositionFirstDetector:
    def __init__(
        self,
        weights_path: str,
        *,
        confidence: float = 0.12,
        image_size: int = 640,
        augment: bool = True,
        use_circle_fallback: bool = True,
        circle_min_radius: int = 12,
        circle_max_radius: int = 28,
        circle_param2: float = 32,
        circle_min_distance: int = 24,
    ):
        self.yolo = YoloPieceDetector(
            weights_path,
            confidence=confidence,
            image_size=image_size,
            augment=augment,
            exclude_classes=(),
        )
        self.use_circle_fallback = bool(use_circle_fallback)
        self.circle = PieceCandidateDetector(
            min_radius_px=circle_min_radius,
            max_radius_px=circle_max_radius,
            param1=110,
            param2=circle_param2,
            min_distance_px=circle_min_distance,
        ) if self.use_circle_fallback else None

    def detect(self, color_bgr) -> list[PieceDetection]:
        yolo_detections = self.yolo.detect(color_bgr)
        if not self.circle:
            return yolo_detections
        circle_candidates = self.circle.detect(color_bgr)
        return merge_yolo_and_circle_candidates(yolo_detections, circle_candidates)
