"""Object detection at the pick station (OpenCV).

Pipeline, as described in the project report:

1. grab a frame from the overhead webcam
2. convert to grayscale and median-blur to suppress noise
3. find circular objects with the Hough Circle Transform
4. average the BGR colour of a patch at each circle's centre
5. classify that colour (see :mod:`sortarm.colors`)
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .colors import classify_bgr, command_for


@dataclass(frozen=True)
class HoughParams:
    """cv2.HoughCircles parameters. Defaults are the values from the report."""

    dp: float = 1.0
    min_dist: int = 100
    param1: int = 100
    param2: int = 60
    min_radius: int = 10
    max_radius: int = 200
    blur_ksize: int = 5


@dataclass(frozen=True)
class Detection:
    x: int
    y: int
    radius: int
    bgr: Tuple[int, int, int]
    colour: str

    @property
    def command(self) -> Optional[str]:
        return command_for(self.colour)


def mean_bgr(frame: np.ndarray, x: int, y: int, radius: int,
             fraction: float = 0.5) -> Tuple[int, int, int]:
    """Average colour of a square patch centred on (x, y).

    The patch spans ``fraction`` of the radius, so it stays inside the object
    and ignores the edge where the background bleeds in.
    """
    h, w = frame.shape[:2]
    half = max(1, int(radius * fraction / 1.414))
    x0, x1 = max(0, x - half), min(w, x + half + 1)
    y0, y1 = max(0, y - half), min(h, y + half + 1)
    patch = frame[y0:y1, x0:x1].reshape(-1, 3)
    b, g, r = patch.mean(axis=0)
    return int(round(b)), int(round(g)), int(round(r))


def detect_objects(frame: np.ndarray, params: HoughParams = HoughParams()) -> List[Detection]:
    """Return every circular object in ``frame``, largest first."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    gray = cv2.medianBlur(gray, params.blur_ksize)
    circles = cv2.HoughCircles(
        gray, cv2.HOUGH_GRADIENT, params.dp, minDist=params.min_dist,
        param1=params.param1, param2=params.param2,
        minRadius=params.min_radius, maxRadius=params.max_radius,
    )
    if circles is None:
        return []

    h, w = frame.shape[:2]
    found = []
    for cx, cy, r in np.around(circles[0]).astype(int):
        if not (0 <= cx < w and 0 <= cy < h):
            continue
        bgr = mean_bgr(frame, int(cx), int(cy), int(r))
        found.append(Detection(int(cx), int(cy), int(r), bgr, classify_bgr(*bgr)))
    found.sort(key=lambda d: d.radius, reverse=True)
    return found


def draw_overlay(frame: np.ndarray, detections: Sequence[Detection],
                 fps: Optional[float] = None, status: Optional[str] = None) -> np.ndarray:
    """Annotate ``frame`` in place and return it."""
    for d in detections:
        cv2.circle(frame, (d.x, d.y), d.radius, (0, 255, 0), 2)
        cv2.circle(frame, (d.x, d.y), 2, (0, 0, 255), 3)
        label = d.colour + (f" -> {d.command}" if d.command else "")
        cv2.putText(frame, label, (d.x - 50, d.y - d.radius - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
    if fps is not None:
        cv2.putText(frame, f"FPS: {fps:.1f}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 0), 2, cv2.LINE_AA)
    if status:
        cv2.putText(frame, status, (10, frame.shape[0] - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2, cv2.LINE_AA)
    return frame
