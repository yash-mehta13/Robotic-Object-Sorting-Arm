"""A stand-in for the Arduino so the host can run with no hardware attached.

It speaks enough of the protocol for the sorting loop (`--dry-run`) and the
tests: PING, STATUS, POSE, HOME, SORT/R/G/B, STOP, SPEED, VERBOSE. Motion takes
``cycle_s`` seconds of wall-clock time. For a faithful simulation of the real
firmware logic use the C++ simulator in firmware/sim instead.
"""
from __future__ import annotations

import time
from collections import deque
from typing import Deque, List, Tuple


class FakeArmPort:
    def __init__(self, cycle_s: float = 0.0, move_s: float = 0.0):
        self.cycle_s = cycle_s
        self.move_s = move_s
        self._out: Deque[str] = deque(["EVT READY SortingArm fw=fake cal=DEFAULT"])
        self._pending: List[Tuple[float, str]] = []
        self._busy_until = 0.0
        self.sorted = {"R": 0, "G": 0, "B": 0}
        self.received: List[str] = []
        self.closed = False

    # ---- serial.Serial interface -------------------------------------------
    def write(self, data: bytes) -> int:
        for line in data.decode("ascii").splitlines():
            if line.strip():
                self._handle(line.strip().upper())
        return len(data)

    def readline(self) -> bytes:
        self._release_due()
        if self._out:
            return (self._out.popleft() + "\r\n").encode("ascii")
        return b""

    def close(self) -> None:
        self.closed = True

    # ---- behaviour -----------------------------------------------------------
    def _release_due(self) -> None:
        now = time.monotonic()
        due = [p for p in self._pending if p[0] <= now]
        self._pending = [p for p in self._pending if p[0] > now]
        for _, line in sorted(due):
            self._out.append(line)

    def _busy(self) -> bool:
        return time.monotonic() < self._busy_until

    def _schedule(self, delay: float, line: str) -> None:
        t = time.monotonic() + delay
        self._busy_until = t
        self._pending.append((t, line))

    def _handle(self, line: str) -> None:
        self.received.append(line)
        tok = line.split()
        cmd = tok[0]
        reply = self._out.append
        if cmd == "PING":
            reply("OK PONG")
        elif cmd == "STATUS":
            s = self.sorted
            mode = "SORTING" if self._busy() else "IDLE"
            reply(f"OK STATUS mode={mode} bin=- step=- speed=100 "
                  f"sorted={s['R']},{s['G']},{s['B']} cal=DEFAULT")
        elif cmd == "POSE":
            reply("OK POSE 90 100 90 40")
        elif cmd == "STOP":
            self._pending.clear()
            self._busy_until = 0.0
            reply("OK STOP")
        elif cmd in ("SPEED", "VERBOSE"):
            reply("OK " + " ".join(tok))
        elif cmd in ("HOME", "SORT", "R", "G", "B"):
            if self._busy():
                reply("ERR BUSY")
                return
            if cmd == "HOME":
                reply("OK HOME")
                self._schedule(self.move_s, "EVT DONE MOVE")
                return
            letter = tok[1] if cmd == "SORT" and len(tok) == 2 else cmd
            if letter not in self.sorted:
                reply("ERR BAD_ARGS")
                return
            self.sorted[letter] += 1
            reply(f"OK SORT {letter}")
            self._schedule(self.cycle_s, f"EVT DONE SORT {letter} {self.sorted[letter]}")
        else:
            reply("ERR UNKNOWN_COMMAND")
