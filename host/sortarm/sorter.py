"""The sorting loop: detect -> debounce -> send one SORT -> wait for DONE.

This module has no OpenCV dependency; it consumes lists of detections, which
makes it easy to test and to reuse with a different detector.
"""
from __future__ import annotations

from typing import Optional, Sequence

from .colors import command_for


class StableColour:
    """Report a colour once it has been seen for N consecutive frames.

    Fires once per object: after firing it stays quiet until the colour
    changes or the pick station is seen empty.
    """

    def __init__(self, frames_required: int = 5):
        if frames_required < 1:
            raise ValueError("frames_required must be >= 1")
        self.frames_required = frames_required
        self.reset()

    def reset(self) -> None:
        self._colour: Optional[str] = None
        self._count = 0
        self._fired = False

    def update(self, colour: Optional[str]) -> Optional[str]:
        if colour != self._colour:
            self._colour, self._count, self._fired = colour, 0, False
        if colour is None:
            return None
        self._count += 1
        if not self._fired and self._count >= self.frames_required:
            self._fired = True
            return colour
        return None


class SortingSession:
    """Glue between a detector, the arm and the log."""

    def __init__(self, link, logger=None, frames_required: int = 5):
        self.link = link
        self.logger = logger
        self.debounce = StableColour(frames_required)
        self.busy_with: Optional[str] = None
        self.completed = 0

    @property
    def status(self) -> str:
        return f"sorting {self.busy_with}..." if self.busy_with else f"ready ({self.completed} sorted)"

    def on_frame(self, detections: Sequence) -> Optional[str]:
        """Process one frame. Returns the command sent this frame, if any."""
        if self.busy_with:
            for ev in self.link.poll():
                if ev.startswith("EVT DONE SORT"):
                    self.busy_with = None
                    self.completed += 1
                    # The arm moved through the view; start fresh.
                    self.debounce.reset()
            return None

        primary = detections[0] if detections else None
        stable = self.debounce.update(primary.colour if primary else None)
        cmd = command_for(stable)
        if cmd is None:
            return None
        self.link.sort(cmd, wait=False)
        self.busy_with = cmd
        if self.logger:
            self.logger.log(primary, cmd)
        return cmd
