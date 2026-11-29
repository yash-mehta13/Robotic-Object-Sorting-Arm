"""Command line: ``python -m sortarm <command>``.

  run         camera -> classify -> sort loop (the full system)
  colour-id   live colour identifier from the report (no arm needed)
  send        send protocol commands and print the replies
  console     interactive terminal for jogging and calibrating the arm
  ports       list serial ports
"""
from __future__ import annotations

import argparse
import sys
import time

from .link import ArmError, ArmLink, DEFAULT_BAUD


def _open_link(args) -> ArmLink:
    if getattr(args, "dry_run", False):
        from .fake import FakeArmPort

        print("dry run: using a simulated arm (no serial port)")
        link = ArmLink(FakeArmPort(cycle_s=args.fake_cycle))
        link.wait_ready(0.5)
        return link
    if not args.port:
        sys.exit("error: --port is required (or use --dry-run). Try `python -m sortarm ports`.")
    echo = print if getattr(args, "echo", False) else None
    return ArmLink.open(args.port, args.baud, echo=echo)


def cmd_run(args) -> int:
    import cv2

    from .logger import CsvLogger
    from .sorter import SortingSession
    from .vision import HoughParams, detect_objects, draw_overlay

    link = _open_link(args)
    logger = CsvLogger(args.log) if args.log else None
    session = SortingSession(link, logger, frames_required=args.frames)
    params = HoughParams(param2=args.param2, min_radius=args.min_radius,
                         max_radius=args.max_radius)
    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        sys.exit(f"error: could not open camera {args.camera}")

    print("sorting... press q (or w) in the video window to quit")
    prev = time.monotonic()
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("error: could not read frame")
                break
            detections = detect_objects(frame, params)
            sent = session.on_frame(detections)
            if sent:
                print(f"{time.strftime('%H:%M:%S')}  {detections[0].colour:<6} -> bin {sent}")
            now = time.monotonic()
            fps = 1.0 / max(now - prev, 1e-6)
            prev = now
            if not args.no_window:
                cv2.imshow("Robotic Object Sorting Arm", draw_overlay(frame, detections, fps, session.status))
                if cv2.waitKey(1) & 0xFF in (ord("q"), ord("w")):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        cv2.destroyAllWindows()
        if session.busy_with:
            link.stop()
        if logger:
            logger.close()
        link.close()
    print(f"sorted {session.completed} object(s)")
    return 0


def cmd_colour_id(args) -> int:
    import cv2

    from .colors import classify_bgr
    from .vision import mean_bgr

    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        sys.exit(f"error: could not open camera {args.camera}")
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        h, w = frame.shape[:2]
        cx, cy = w // 2, h // 2
        b, g, r = mean_bgr(frame, cx, cy, 20)
        name = classify_bgr(b, g, r)
        cv2.drawMarker(frame, (cx, cy), (255, 255, 255), cv2.MARKER_CROSS, 20, 2)
        overlay = frame.copy()
        cv2.rectangle(overlay, (0, 0), (w, 60), (b, g, r), -1)
        frame = cv2.addWeighted(overlay, 0.7, frame, 0.3, 0)
        cv2.putText(frame, f"{name.upper()} ({b}, {g}, {r})", (10, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
        cv2.imshow("Colour Identifier", frame)
        if cv2.waitKey(1) & 0xFF in (ord("q"), ord("w")):
            break
    cap.release()
    cv2.destroyAllWindows()
    return 0


def cmd_send(args) -> int:
    link = _open_link(args)
    rc = 0
    try:
        for line in args.commands:
            try:
                reply = link.command(line)
                for extra in link.last_lines:
                    print(extra)
                print(reply)
                if args.wait and reply.split()[1] in ("SORT", "HOME", "GOTO", "MOVE", "JOG", "GRIP"):
                    print(link.wait_event("EVT DONE", args.timeout))
            except ArmError as e:
                print(e, file=sys.stderr)
                rc = 1
    finally:
        link.close()
    return rc


CONSOLE_HELP = """\
Type protocol commands (see docs/protocol.md), e.g.
  JOG BASE +5      JOG SHOULDER 70     GRIP CLOSE      POSE
  CAL HERE R_PLACE CAL GRIP CLOSED     CAL SAVE        CAL DUMP
  SORT R           STOP                HOME            STATUS
Shortcuts:  b/s/e/g <+-deg>  = JOG BASE/SHOULDER/ELBOW/GRIPPER by a step
            here <WAYPOINT>  = CAL HERE <WAYPOINT>
Ctrl-D or 'quit' to exit."""

_SHORTCUTS = {"b": "BASE", "s": "SHOULDER", "e": "ELBOW", "g": "GRIPPER"}


def _expand(line: str) -> str:
    tok = line.split()
    if len(tok) == 2 and tok[0].lower() in _SHORTCUTS:
        step = tok[1] if tok[1][0] in "+-" else "+" + tok[1]
        return f"JOG {_SHORTCUTS[tok[0].lower()]} {step}"
    if len(tok) == 2 and tok[0].lower() == "here":
        return f"CAL HERE {tok[1]}"
    return line


def cmd_console(args) -> int:
    link = _open_link(args)
    print(CONSOLE_HELP)
    try:
        while True:
            for ev in link.poll():
                print(ev)
            try:
                line = input("arm> ").strip()
            except EOFError:
                break
            if line.lower() in ("quit", "exit"):
                break
            if not line:
                continue
            if line.lower() == "help":
                print(CONSOLE_HELP)
                continue
            try:
                reply = link.command(_expand(line))
                for extra in link.last_lines:
                    print(extra)
                print(reply)
                if reply.split()[1] in ("HOME", "GOTO", "MOVE", "JOG", "GRIP"):
                    link.wait_event("EVT DONE MOVE", 30)
            except ArmError as e:
                print(e)
    finally:
        link.close()
    return 0


def cmd_ports(_args) -> int:
    from serial.tools import list_ports

    ports = list(list_ports.comports())
    if not ports:
        print("no serial ports found")
    for p in ports:
        print(f"{p.device:<20} {p.description}")
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="sortarm", description="Robotic Object Sorting Arm host tools")
    sub = p.add_subparsers(dest="cmd", required=True)

    def serial_opts(sp):
        sp.add_argument("--port", help="serial port, e.g. COM3 or /dev/ttyACM0")
        sp.add_argument("--baud", type=int, default=DEFAULT_BAUD)
        sp.add_argument("--dry-run", action="store_true", help="use a simulated arm")
        sp.add_argument("--fake-cycle", type=float, default=3.0,
                        help="simulated cycle time in seconds (dry run)")
        sp.add_argument("--echo", action="store_true", help="print raw UART traffic")

    run = sub.add_parser("run", help="run the full camera -> arm sorting loop")
    serial_opts(run)
    run.add_argument("--camera", type=int, default=0)
    run.add_argument("--frames", type=int, default=5,
                     help="consecutive frames a colour must be seen before sorting")
    run.add_argument("--log", default="sort_log.csv", help="CSV log file ('' to disable)")
    run.add_argument("--param2", type=int, default=60, help="Hough accumulator threshold")
    run.add_argument("--min-radius", type=int, default=10)
    run.add_argument("--max-radius", type=int, default=200)
    run.add_argument("--no-window", action="store_true")
    run.set_defaults(func=cmd_run)

    cid = sub.add_parser("colour-id", help="live colour identifier (no arm)")
    cid.add_argument("--camera", type=int, default=0)
    cid.set_defaults(func=cmd_colour_id)

    send = sub.add_parser("send", help="send commands, print replies")
    serial_opts(send)
    send.add_argument("commands", nargs="+", help='e.g. PING "SORT R"')
    send.add_argument("--wait", action="store_true", help="wait for motion to finish")
    send.add_argument("--timeout", type=float, default=60.0)
    send.set_defaults(func=cmd_send)

    con = sub.add_parser("console", help="interactive jog / calibration terminal")
    serial_opts(con)
    con.set_defaults(func=cmd_console)

    ports = sub.add_parser("ports", help="list serial ports")
    ports.set_defaults(func=cmd_ports)
    return p


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    return args.func(args)
