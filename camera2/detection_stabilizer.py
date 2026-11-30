"""Geometry-first short-term detection stabilizer.

Association is based on box geometry rather than class equality so a piece
whose class flickers between frames can still retain its position track.
"""
from __future__ import annotations
from dataclasses import dataclass
from typing import Iterable

from camera2.yolo_detector import PieceDetection


def _iou(a, b) -> float:
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0.0, ix2 - ix1), max(0.0, iy2 - iy1)
    inter = iw * ih
    area_a = max(0.0, ax2 - ax1) * max(0.0, ay2 - ay1)
    area_b = max(0.0, bx2 - bx1) * max(0.0, by2 - by1)
    return inter / max(1e-9, area_a + area_b - inter)


def _center_distance(a, b) -> float:
    ax = (a[0] + a[2]) * 0.5
    ay = (a[1] + a[3]) * 0.5
    bx = (b[0] + b[2]) * 0.5
    by = (b[1] + b[3]) * 0.5
    return ((ax - bx) ** 2 + (ay - by) ** 2) ** 0.5


@dataclass
class _Track:
    detection: PieceDetection
    hits: int = 1
    misses: int = 0


class DetectionStabilizer:
    def __init__(self, *, min_hits: int = 2, max_missed: int = 3,
                 iou_threshold: float = 0.18, center_distance_ratio: float = 0.35):
        self.min_hits = int(min_hits)
        self.max_missed = int(max_missed)
        self.iou_threshold = float(iou_threshold)
        self.center_distance_ratio = float(center_distance_ratio)
        self._tracks: list[_Track] = []

    def reset(self) -> None:
        self._tracks.clear()

    def update(self, detections: Iterable[PieceDetection]) -> list[PieceDetection]:
        incoming = list(detections)
        matched_tracks: set[int] = set()
        matched_dets: set[int] = set()
        pairs = []
        for ti, track in enumerate(self._tracks):
            old = track.detection.bbox_xyxy
            old_diag = ((old[2]-old[0])**2 + (old[3]-old[1])**2) ** 0.5
            for di, det in enumerate(incoming):
                new = det.bbox_xyxy
                overlap = _iou(old, new)
                distance = _center_distance(old, new)
                new_diag = ((new[2]-new[0])**2 + (new[3]-new[1])**2) ** 0.5
                near = distance <= max(8.0, self.center_distance_ratio * max(old_diag, new_diag))
                if overlap >= self.iou_threshold or near:
                    pairs.append((overlap, -distance, ti, di))

        for _, _, ti, di in sorted(pairs, reverse=True):
            if ti in matched_tracks or di in matched_dets:
                continue
            track = self._tracks[ti]
            det = incoming[di]
            track.hits += 1
            track.misses = 0
            old = track.detection.bbox_xyxy
            new = det.bbox_xyxy
            # Keep positions responsive; source/class are always fresh.
            alpha = 0.65
            box = tuple(alpha * n + (1.0 - alpha) * o for o, n in zip(old, new))
            track.detection = PieceDetection(
                det.class_name, det.confidence, box, det.class_id, det.source
            )
            matched_tracks.add(ti)
            matched_dets.add(di)

        for ti, track in enumerate(self._tracks):
            if ti not in matched_tracks:
                track.misses += 1
        for di, det in enumerate(incoming):
            if di not in matched_dets:
                self._tracks.append(_Track(det))

        self._tracks = [t for t in self._tracks if t.misses <= self.max_missed]
        return [t.detection for t in self._tracks if t.hits >= self.min_hits and t.misses == 0]
