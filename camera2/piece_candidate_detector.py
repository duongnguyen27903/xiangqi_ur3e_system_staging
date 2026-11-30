"""Classical circular-piece candidate detector for data collection only.

Hough circles can propose round Xiangqi pieces before a YOLO model is trained.
It does NOT classify piece identity and must never be used to trigger robot
motion. The user must review candidates and train a semantic detector.
"""
from __future__ import annotations
from dataclasses import dataclass
import cv2
import numpy as np


@dataclass(frozen=True)
class CircleCandidate:
    bbox_xyxy: tuple[int, int, int, int]
    center_uv: tuple[float, float]
    radius_px: float


class PieceCandidateDetector:
    def __init__(self, min_radius_px: int = 12, max_radius_px: int = 22,
                 param1: float = 110, param2: float = 32, min_distance_px: int = 24):
        self.min_radius_px = int(min_radius_px)
        self.max_radius_px = int(max_radius_px)
        self.param1 = float(param1)
        self.param2 = float(param2)
        self.min_distance_px = int(min_distance_px)

    def detect(self, bgr: np.ndarray) -> list[CircleCandidate]:
        if bgr is None or bgr.ndim != 3 or bgr.shape[2] != 3:
            raise ValueError("Expected a BGR color image")
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        enhanced = clahe.apply(gray)
        blurred = cv2.medianBlur(enhanced, 5)
        circles = cv2.HoughCircles(
            blurred, cv2.HOUGH_GRADIENT, dp=1.2,
            minDist=self.min_distance_px,
            param1=self.param1, param2=self.param2,
            minRadius=self.min_radius_px, maxRadius=self.max_radius_px,
        )
        if circles is None:
            return []
        h, w = gray.shape
        result = []
        for x, y, radius in np.round(circles[0]).astype(int):
            x1, y1 = max(0, x-radius), max(0, y-radius)
            x2, y2 = min(w-1, x+radius), min(h-1, y+radius)
            result.append(CircleCandidate((x1, y1, x2, y2), (float(x), float(y)), float(radius)))
        return result
