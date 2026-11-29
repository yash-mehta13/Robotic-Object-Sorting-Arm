import importlib.util

import pytest

from sortarm.colors import bgr_to_hsv, classify_bgr, command_for


@pytest.mark.parametrize("bgr,expected", [
    ((0, 0, 255), "red"),
    ((0, 255, 0), "green"),
    ((255, 0, 0), "blue"),
    ((0, 255, 255), "yellow"),
    ((0, 165, 255), "orange"),
    ((128, 0, 128), "purple"),
    ((255, 255, 255), "white"),
    ((128, 128, 128), "gray"),
    ((0, 0, 0), "black"),
    ((40, 40, 200), "red"),      # a realistic, slightly dull red
    ((60, 170, 40), "green"),
    ((200, 90, 30), "blue"),
])
def test_classify_reference_colours(bgr, expected):
    assert classify_bgr(*bgr) == expected


def test_commands_only_for_sorted_colours():
    assert command_for("red") == "R"
    assert command_for("green") == "G"
    assert command_for("blue") == "B"
    assert command_for("yellow") is None
    assert command_for(None) is None


@pytest.mark.skipif(importlib.util.find_spec("cv2") is None, reason="needs OpenCV")
def test_hsv_matches_opencv():
    import cv2
    import numpy as np

    rng = np.random.default_rng(0)
    for b, g, r in rng.integers(0, 256, size=(500, 3)):
        ref = cv2.cvtColor(np.uint8([[[b, g, r]]]), cv2.COLOR_BGR2HSV)[0][0]
        h, s, v = bgr_to_hsv(int(b), int(g), int(r))
        assert abs(int(ref[0]) - h) <= 1 or abs(int(ref[0]) - h) == 179
        assert abs(int(ref[1]) - s) <= 1
        assert abs(int(ref[2]) - v) <= 1


@pytest.mark.skipif(importlib.util.find_spec("cv2") is None, reason="needs OpenCV")
def test_same_answer_as_the_report_classifier():
    """The packaged classifier must agree with the original report code."""
    import numpy as np

    spec = importlib.util.spec_from_file_location(
        "colour_identifier", __file__.replace("tests/test_colors.py", "legacy/colour_identifier.py"))
    legacy = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(legacy)

    rng = np.random.default_rng(1)
    mismatches = 0
    samples = rng.integers(0, 256, size=(2000, 3))
    for b, g, r in samples:
        if legacy.get_color_name(int(b), int(g), int(r)) != classify_bgr(int(b), int(g), int(r)):
            mismatches += 1
    # Only pixels sitting exactly on a threshold may differ by rounding.
    assert mismatches / len(samples) < 0.01
