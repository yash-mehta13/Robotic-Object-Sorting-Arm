"""Colour classification.

The thresholds are the ones from the project report (section IV), applied in
OpenCV's 8-bit HSV convention: H in [0, 180), S and V in [0, 255]. The
conversion is done with :mod:`colorsys` so this module has no OpenCV
dependency and can be unit-tested anywhere.
"""
from __future__ import annotations

import colorsys
from typing import Optional, Tuple

#: Which colours the arm sorts, and the UART command for each bin.
COLOUR_TO_COMMAND = {"red": "R", "green": "G", "blue": "B"}


def bgr_to_hsv(b: int, g: int, r: int) -> Tuple[int, int, int]:
    """Convert an 8-bit BGR pixel to OpenCV-style HSV (H 0-179, S/V 0-255)."""
    h, s, v = colorsys.rgb_to_hsv(r / 255.0, g / 255.0, b / 255.0)
    return int(round(h * 180.0)) % 180, int(round(s * 255.0)), int(round(v * 255.0))


def classify_bgr(b: int, g: int, r: int) -> str:
    """Name the colour of a BGR pixel.

    Returns one of: black, white, gray, red, orange, yellow, green, blue,
    purple.
    """
    h, s, v = bgr_to_hsv(b, g, r)
    if v < 50:
        return "black"
    if v > 200 and s < 40:
        return "white"
    if s < 60:
        return "gray"
    if h < 10 or h > 160:
        return "red"
    if h < 25:
        return "orange"
    if h < 35:
        return "yellow"
    if h < 85:
        return "green"
    if h < 125:
        return "blue"
    return "purple"


def command_for(colour: Optional[str]) -> Optional[str]:
    """UART command ('R', 'G', 'B') for a colour, or None if it is not sorted."""
    if colour is None:
        return None
    return COLOUR_TO_COMMAND.get(colour)
