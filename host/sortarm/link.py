"""UART client for the arm firmware. Protocol: docs/protocol.md.

Every command gets exactly one immediate reply starting with ``OK`` or ``ERR``.
Motion finishes later and is announced by an ``EVT DONE ...`` line. Events can
arrive between replies, so they are buffered in :attr:`ArmLink.events`.
"""
from __future__ import annotations

import time
from collections import deque
from typing import Deque, Dict, List, Optional, Protocol

DEFAULT_BAUD = 115200


class SerialLike(Protocol):
    """The subset of ``serial.Serial`` that ArmLink needs."""

    def write(self, data: bytes) -> int: ...
    def readline(self) -> bytes: ...  # returns b"" on timeout
    def close(self) -> None: ...


class ArmError(RuntimeError):
    """The firmware answered ``ERR <reason>`` or did not answer in time."""


class ArmLink:
    def __init__(self, port: SerialLike, echo=None):
        self.port = port
        self.events: Deque[str] = deque()
        self.echo = echo  # optional callable(str) that sees all traffic

    # ---- construction --------------------------------------------------
    @classmethod
    def open(cls, device: str, baud: int = DEFAULT_BAUD, ready_timeout: float = 4.0,
             echo=None) -> "ArmLink":
        import serial  # pyserial; imported lazily so tests do not need it

        link = cls(serial.Serial(device, baud, timeout=0.05), echo=echo)
        link.wait_ready(ready_timeout)
        return link

    def close(self) -> None:
        self.port.close()

    # ---- low level -----------------------------------------------------
    def _send(self, line: str) -> None:
        if self.echo:
            self.echo(f"> {line}")
        self.port.write((line + "\n").encode("ascii"))

    def _read(self, deadline: float) -> Optional[str]:
        while time.monotonic() < deadline:
            raw = self.port.readline()
            if raw:
                line = raw.decode("ascii", errors="replace").strip()
                if line:
                    if self.echo:
                        self.echo(f"< {line}")
                    return line
        return None

    def poll(self) -> List[str]:
        """Collect any events that have arrived, without waiting long."""
        deadline = time.monotonic() + 0.001
        # On a real serial port readline() blocks for its timeout when no data
        # is waiting; skip it so the video loop keeps its frame rate.
        while getattr(self.port, "in_waiting", 1) > 0:
            line = self._read(deadline)
            if line is None:
                break
            self.events.append(line)
        out = list(self.events)
        self.events.clear()
        return out

    # ---- protocol --------------------------------------------------------
    def wait_ready(self, timeout: float = 4.0) -> None:
        """Wait for the boot banner (opening the port resets an UNO).

        Falls back to PING for boards that did not reset.
        """
        deadline = time.monotonic() + timeout
        while True:
            line = self._read(deadline)
            if line is None:
                break
            if line.startswith("EVT READY"):
                return
        self.ping()

    def command(self, line: str, timeout: float = 2.0) -> str:
        """Send one command and return its ``OK ...`` reply.

        Intermediate lines (e.g. the body of ``CAL DUMP``) are available in
        :attr:`last_lines`. Raises :class:`ArmError` on ``ERR`` or timeout.
        """
        self._send(line)
        self.last_lines: List[str] = []
        deadline = time.monotonic() + timeout
        while True:
            reply = self._read(deadline)
            if reply is None:
                raise ArmError(f"no reply to {line!r}")
            if reply.startswith("OK"):
                return reply
            if reply.startswith("ERR"):
                raise ArmError(f"{line!r} -> {reply}")
            if reply.startswith("EVT"):
                self.events.append(reply)
            else:
                self.last_lines.append(reply)

    def wait_event(self, prefix: str, timeout: float) -> str:
        """Block until an event starting with ``prefix`` arrives."""
        for i, ev in enumerate(self.events):
            if ev.startswith(prefix):
                del self.events[i]
                return ev
        deadline = time.monotonic() + timeout
        while True:
            line = self._read(deadline)
            if line is None:
                raise ArmError(f"timed out waiting for {prefix!r}")
            if line.startswith(prefix):
                return line
            self.events.append(line)

    # ---- convenience -------------------------------------------------------
    def ping(self) -> None:
        self.command("PING")

    def sort(self, letter: str, wait: bool = True, timeout: float = 60.0) -> Optional[int]:
        """Run one pick-and-place cycle into bin ``letter`` ('R', 'G' or 'B').

        With ``wait`` it blocks until the cycle is done and returns the
        firmware's running count for that bin.
        """
        letter = letter.upper()
        self.command(f"SORT {letter}")
        if not wait:
            return None
        done = self.wait_event(f"EVT DONE SORT {letter}", timeout)
        return int(done.split()[-1])

    def home(self, timeout: float = 30.0) -> None:
        self.command("HOME")
        self.wait_event("EVT DONE MOVE", timeout)

    def stop(self) -> str:
        return self.command("STOP")

    def pose(self) -> List[int]:
        return [int(v) for v in self.command("POSE").split()[2:]]

    def status(self) -> Dict[str, str]:
        fields = self.command("STATUS").split()[2:]
        return dict(f.split("=", 1) for f in fields)
