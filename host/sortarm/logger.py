"""CSV log of sorted objects (successor of the report's Circle_log.csv)."""
from __future__ import annotations

import csv
import os
from datetime import datetime

FIELDS = ["timestamp", "x", "y", "radius", "b", "g", "r", "colour", "command"]


class CsvLogger:
    def __init__(self, path: str):
        self.path = path
        new_file = not os.path.exists(path) or os.path.getsize(path) == 0
        self._fh = open(path, "a", newline="")
        self._writer = csv.writer(self._fh)
        if new_file:
            self._writer.writerow(FIELDS)
            self._fh.flush()

    def log(self, detection, command: str) -> None:
        b, g, r = detection.bgr
        self._writer.writerow([
            datetime.now().isoformat(timespec="milliseconds"),
            detection.x, detection.y, detection.radius, b, g, r,
            detection.colour, command,
        ])
        self._fh.flush()

    def close(self) -> None:
        self._fh.close()
