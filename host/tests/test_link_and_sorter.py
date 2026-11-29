import time

import pytest

from sortarm.cli import _expand
from sortarm.fake import FakeArmPort
from sortarm.link import ArmError, ArmLink
from sortarm.sorter import SortingSession, StableColour


class D:
    """Minimal detection stand-in."""

    def __init__(self, colour, x=1, y=2, radius=3, bgr=(4, 5, 6)):
        self.colour, self.x, self.y, self.radius, self.bgr = colour, x, y, radius, bgr


def make_link(**kw):
    link = ArmLink(FakeArmPort(**kw))
    link.wait_ready(0.2)
    return link


# ---- ArmLink -------------------------------------------------------------------
def test_ready_ping_status_pose():
    link = make_link()
    link.ping()
    assert link.status()["mode"] == "IDLE"
    assert link.pose() == [90, 100, 90, 40]


def test_sort_waits_for_done_and_returns_count():
    link = make_link()
    assert link.sort("r") == 1
    assert link.sort("R") == 2
    assert link.port.received[-1] == "SORT R"


def test_err_reply_raises():
    link = make_link()
    with pytest.raises(ArmError, match="UNKNOWN_COMMAND"):
        link.command("FLY")
    with pytest.raises(ArmError, match="BAD_ARGS"):
        link.command("SORT X")


def test_busy_and_event_buffering():
    link = make_link(cycle_s=0.15)
    link.sort("G", wait=False)
    with pytest.raises(ArmError, match="BUSY"):
        link.command("SORT B")
    assert link.wait_event("EVT DONE SORT G", 2.0) == "EVT DONE SORT G 1"


def test_timeout_raises():
    class Silent:
        def write(self, data): return len(data)
        def readline(self): return b""
        def close(self): pass

    with pytest.raises(ArmError, match="no reply"):
        ArmLink(Silent()).command("PING", timeout=0.05)


# ---- StableColour -----------------------------------------------------------------
def test_debounce_requires_consecutive_frames_and_fires_once():
    s = StableColour(3)
    assert [s.update(c) for c in ["red", "red", "red", "red", "red"]] == [None, None, "red", None, None]


def test_debounce_resets_on_change_or_empty():
    s = StableColour(2)
    out = [s.update(c) for c in ["red", "blue", "blue", None, "blue", "blue"]]
    assert out == [None, None, "blue", None, None, "blue"]


def test_debounce_rejects_bad_config():
    with pytest.raises(ValueError):
        StableColour(0)


# ---- SortingSession -------------------------------------------------------------
def test_session_sorts_one_object_then_waits_for_the_arm(tmp_path):
    from sortarm.logger import CsvLogger

    log = CsvLogger(str(tmp_path / "log.csv"))
    link = make_link(cycle_s=0.1)
    session = SortingSession(link, log, frames_required=3)

    sent = [session.on_frame([D("red")]) for _ in range(3)]
    assert sent == [None, None, "R"]
    assert session.busy_with == "R"
    # While the arm is busy, new detections are ignored.
    assert session.on_frame([D("blue")]) is None

    time.sleep(0.15)
    session.on_frame([])
    assert session.busy_with is None and session.completed == 1

    log.close()
    rows = (tmp_path / "log.csv").read_text().splitlines()
    assert rows[0].startswith("timestamp,x,y,radius")
    assert rows[1].endswith(",red,R")


def test_session_ignores_unsorted_colours():
    session = SortingSession(make_link(), frames_required=1)
    assert session.on_frame([D("yellow")]) is None
    assert session.on_frame([]) is None
    assert session.busy_with is None


# ---- console shortcuts --------------------------------------------------------------
@pytest.mark.parametrize("line,expected", [
    ("b 5", "JOG BASE +5"),
    ("s -10", "JOG SHOULDER -10"),
    ("g +3", "JOG GRIPPER +3"),
    ("here R_PLACE", "CAL HERE R_PLACE"),
    ("CAL SAVE", "CAL SAVE"),
])
def test_console_shortcuts(line, expected):
    assert _expand(line) == expected
