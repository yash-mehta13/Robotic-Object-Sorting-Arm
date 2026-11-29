import pytest

cv2 = pytest.importorskip("cv2")
np = pytest.importorskip("numpy")

from sortarm.vision import detect_objects, mean_bgr  # noqa: E402


def scene(*discs, size=(480, 640)):
    """Light table (as recommended in docs/vision.md) with coloured discs: (x, y, radius, bgr)."""
    img = np.full((*size, 3), 225, np.uint8)
    for x, y, r, bgr in discs:
        cv2.circle(img, (x, y), r, bgr, -1, lineType=cv2.LINE_AA)
    # Emulate a webcam: slightly soft optics and a little sensor noise.
    img = cv2.GaussianBlur(img, (9, 9), 2)
    noise = np.random.default_rng(0).normal(0, 3, img.shape)
    return np.clip(img + noise, 0, 255).astype(np.uint8)


@pytest.mark.parametrize("bgr,colour,cmd", [
    ((30, 30, 210), "red", "R"),
    ((40, 190, 40), "green", "G"),
    ((200, 80, 20), "blue", "B"),
])
def test_detects_and_classifies_a_disc(bgr, colour, cmd):
    found = detect_objects(scene((320, 240, 60, bgr)))
    assert len(found) == 1
    d = found[0]
    assert abs(d.x - 320) <= 3 and abs(d.y - 240) <= 3
    assert abs(d.radius - 60) <= 6
    assert d.colour == colour
    assert d.command == cmd


def test_largest_object_first():
    found = detect_objects(scene((150, 240, 40, (30, 30, 210)), (450, 240, 80, (200, 80, 20))))
    assert [d.colour for d in found] == ["blue", "red"]


def test_empty_scene():
    assert detect_objects(scene()) == []


def test_works_at_other_resolutions():
    # The report's prototype assumed 640x480; this must not.
    found = detect_objects(scene((900, 600, 90, (40, 190, 40)), size=(720, 1280)))
    assert len(found) == 1 and found[0].colour == "green"


def test_mean_bgr_is_clipped_at_the_border():
    img = np.zeros((10, 10, 3), np.uint8)
    img[:, :] = (10, 20, 30)
    assert mean_bgr(img, 0, 0, 50) == (10, 20, 30)
