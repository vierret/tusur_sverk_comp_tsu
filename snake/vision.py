"""Рендер и распознавание поля в единой системе координат."""
from dataclasses import dataclass

import cv2
import numpy as np

from .field import FIGURES, Field

BGR = {"red": (56, 56, 223), "yellow": (28, 198, 247), "blue": (232, 111, 43)}
HUES = {"red": ((0, 10), (170, 179)), "yellow": ((17, 38),), "blue": ((87, 132),)}
PIXELS_PER_STEP = 240
MARGIN = 0.6


@dataclass(frozen=True)
class Square:
    color: str
    x_m: float
    y_m: float


@dataclass(frozen=True)
class Observation:
    markers: tuple[int, ...]
    squares: tuple[Square, ...]


class BoardVision:
    def __init__(self, field: Field):
        self.field = field
        self.side = round((field.size - 1 + 2 * MARGIN) * PIXELS_PER_STEP)
        dictionary_id = getattr(cv2.aruco, field.dictionary, None)
        if not isinstance(dictionary_id, int):
            raise ValueError(f"Неизвестный словарь ArUco {field.dictionary}")
        self.dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
        if self.dictionary.bytesList.shape[0] <= max(FIGURES):
            raise ValueError("Словарь должен содержать все ID из регламента")
        self.detector = cv2.aruco.ArucoDetector(self.dictionary)

    def pixel(self, cell: tuple[int, int]) -> np.ndarray:
        return np.rint((np.array(cell) + MARGIN) * PIXELS_PER_STEP).astype(int)

    def object_side(self, meters: float) -> int:
        return max(round(meters / self.field.step_m * PIXELS_PER_STEP), 1)

    def board(self, colors: tuple[str, ...]) -> np.ndarray:
        canvas = np.full((self.side, self.side, 3), (245, 247, 249), np.uint8)
        start = self.pixel((0, 0))[0]
        end = self.pixel((self.field.size - 1, self.field.size - 1))[0]
        for n in range(self.field.size):
            location = self.pixel((n, 0))[0]
            cv2.line(canvas, (start, location), (end, location), (193, 200, 207), 2)
            cv2.line(canvas, (location, start), (location, end), (193, 200, 207), 2)
            for j in range(self.field.size):
                cv2.circle(canvas, self.pixel((n, j)), 4, (128, 138, 147), -1)

        marker_side = self.object_side(self.field.marker_side_m)
        for marker, cell in self.field.corners.items():
            x, y = self.pixel(cell) - marker_side // 2
            pad = max(4, marker_side // 4)
            cv2.rectangle(canvas, (x - pad, y - pad), (x + marker_side + pad, y + marker_side + pad),
                          (255, 255, 255), -1)
            patch = cv2.aruco.generateImageMarker(self.dictionary, marker, marker_side)
            canvas[y:y + marker_side, x:x + marker_side] = cv2.cvtColor(patch, cv2.COLOR_GRAY2BGR)

        square_side = self.object_side(self.field.square_side_m)
        for color in colors:
            x, y = self.pixel(self.field.squares[color]) - square_side // 2
            canvas[y:y + square_side, x:x + square_side] = BGR[color]
        return canvas

    def observe(self, frame: np.ndarray) -> Observation:
        corners, ids, _ = self.detector.detectMarkers(frame)
        if ids is None:
            return Observation((), ())
        marker_ids = tuple(sorted(map(int, ids.flatten())))
        pixels = []
        targets = []
        marker_side = self.object_side(self.field.marker_side_m)
        offsets = np.array(((0, 0), (1, 0), (1, 1), (0, 1))) * (marker_side - 1)
        for marker, observed in zip(ids.flat, corners):
            if marker in self.field.corners and marker_ids.count(marker) == 1:
                pixels.extend(observed.reshape(4, 2))
                targets.extend(self.pixel(self.field.corners[marker]) - marker_side // 2 + offsets)
        if not pixels:
            return Observation(marker_ids, ())
        mode = cv2.RANSAC if len(pixels) > 4 else 0
        mapping, inliers = cv2.findHomography(np.float32(pixels), np.float32(targets), mode, 4)
        if mapping is None or (mode and np.count_nonzero(inliers) < len(pixels) - 1):
            return Observation(marker_ids, ())
        flat = cv2.warpPerspective(frame, mapping, (self.side, self.side))
        return Observation(marker_ids, self._squares(flat))

    def _squares(self, flat: np.ndarray) -> tuple[Square, ...]:
        hsv = cv2.cvtColor(flat, cv2.COLOR_BGR2HSV)
        expected_side = self.object_side(self.field.square_side_m)
        squares = []
        for color, ranges in HUES.items():
            mask = np.zeros(hsv.shape[:2], np.uint8)
            for lo, hi in ranges:
                mask |= cv2.inRange(hsv, (lo, 85, 65), (hi, 255, 255))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for contour in contours:
                area = cv2.contourArea(contour)
                if area < (expected_side * 0.45) ** 2:
                    continue
                center, (width, height), _ = cv2.minAreaRect(contour)
                if min(width, height) < 0.8 * max(width, height) or area < 0.8 * width * height:
                    continue
                cell = np.array(center) / PIXELS_PER_STEP - MARGIN
                if np.any(cell < -0.15) or np.any(cell > self.field.size - 0.85):
                    continue
                x, y = cell * self.field.step_m
                squares.append(Square(color, round(float(x), 3), round(float(y), 3)))
        return tuple(sorted(squares, key=lambda square: (square.color, square.x_m, square.y_m)))
