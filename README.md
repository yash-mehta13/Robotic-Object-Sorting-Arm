# Robotic Object Sorting Arm

**A 4-DOF robotic arm that picks up objects and sorts them into bins, run by motion-control firmware on an Arduino UNO.**

[![CI](https://github.com/yash-mehta13/Robotic-Object-Sorting-Arm/actions/workflows/ci.yml/badge.svg)](https://github.com/yash-mehta13/Robotic-Object-Sorting-Arm/actions/workflows/ci.yml)
![Platform](https://img.shields.io/badge/platform-Arduino%20UNO%20(ATmega328P)-00979D)
![Firmware](https://img.shields.io/badge/firmware-Embedded%20C%2B%2B-blue)
![Host](https://img.shields.io/badge/host-Python%20%2B%20OpenCV-3776AB)
![License](https://img.shields.io/badge/license-MIT-green)

<p align="center">
  <img src="docs/assets/report/robotic-arm.png" alt="The 4-DOF servo arm used in the project: laser-cut frame, MG995 and SG90 servos, claw gripper" width="380">
</p>

## Description

The Robotic Object Sorting Arm is a 4-DOF servo arm (base, shoulder, elbow and gripper) that picks objects up and drops each one into the right bin. An Arduino UNO runs the arm's motion-control firmware, written in Embedded C/C++. Commands and status messages travel over UART.

- **Control architecture:** The firmware takes a command such as `SORT R` and turns it into coordinated multi-joint motion. Every joint is interpolated on the same time base, so all the servos start and stop together instead of moving one after another.
- **Motion and calibration:** Each pick-and-place trajectory is taught by hand. You jog the arm to each position and store it in EEPROM. A cycle (approach → grip → lift → move → release) replays those stored positions, so it repeats at the same positions every time.
- **Payload handling:** The arm is rated for a 400 g payload. Every segment follows a jerk-limited S-curve, and every segment that carries the object runs at reduced speed, so the load starts and stops smoothly.
- **Vision (optional front end):** An overhead webcam and a Python/OpenCV host find the object (Hough circle transform) and classify its colour (HSV thresholds). The host then sends `R`, `G` or `B` to the arm. Any other UART client can drive the arm the same way.
- **Outcome:** The result is a repeatable, automated sorting workflow. It shows how embedded firmware turns high-level commands into coordinated physical motion.

<p align="center">
  <img src="docs/assets/system-architecture.svg" alt="System architecture: webcam to Python/OpenCV host to Arduino UNO firmware over UART, firmware to four servos over PWM" width="100%">
</p>

## Contents

| Path | What it is |
|---|---|
| [`firmware/sorting_arm/`](firmware/sorting_arm) | Arduino sketch: UART command interpreter, synchronised motion, pick-and-place sequencer, EEPROM calibration |
| [`firmware/test/`](firmware/test) · [`firmware/sim/`](firmware/sim) | Desktop unit tests and a simulator that run the **same** firmware core without a board |
| [`host/sortarm/`](host/sortarm) | Python package: OpenCV detection, colour classification, UART client, sorting loop, calibration console |
| [`host/legacy/`](host/legacy) | The original scripts from the project reports, kept for reference |
| [`docs/`](docs) | Architecture, UART protocol, hand-calibration guide, hardware and wiring, vision pipeline |
| [`tools/`](tools) | Script that plots a simulated sort cycle |

## How a sort cycle works

<p align="center">
  <img src="docs/assets/pick-place-cycle.svg" alt="Nine-segment pick-and-place cycle" width="100%">
</p>

Each segment moves between **hand-taught waypoints**, so the cycle for a given bin is identical every time. The chart below is the actual firmware output for one cycle, recorded with the simulator. All joints move in lockstep on smooth S-curves, and the shaded segments, where the arm carries the object, run slower:

<p align="center">
  <img src="docs/assets/sort-cycle-trajectory.png" alt="Joint angles over one sort cycle, generated from the firmware simulator" width="100%">
</p>

More detail: [motion control](docs/motion-control.md) · [architecture](docs/architecture.md)

## Hardware

| Component | Part | Notes |
|---|---|---|
| Controller | Arduino UNO (ATmega328P, 16 MHz) | UART over USB at 115200 baud |
| J0 Base, J1 Shoulder | MG995 metal-gear servos | high-torque joints that carry the load |
| J2 Elbow, J3 Gripper | SG90 micro servos | light joints |
| Camera | Logitech USB webcam, overhead | only needed for vision-based sorting |
| Power | separate 5–6 V DC supply, ≥ 3 A | **never** power the servos from the UNO's 5 V pin |
| Frame | laser-cut 4-axis arm with claw gripper | reach ≈ 23 cm |

Rated specifications from the project report: **4 axes + gripper · 400 g payload · ~250 g grip force · 23 cm reach · 5–6 V**.

<p align="center">
  <img src="docs/assets/wiring.svg" alt="Wiring: D3, D5, D6, D9 to servo signals; external supply to servo power; common ground" width="90%">
</p>

Full bill of materials, pin map and power notes: [docs/hardware.md](docs/hardware.md)

## Quick start

### 1. Flash the firmware

Using the Arduino IDE: open `firmware/sorting_arm/sorting_arm.ino`, choose **Arduino UNO**, then click Upload. The Servo and EEPROM libraries are bundled with the IDE.

Or using [arduino-cli](https://arduino.github.io/arduino-cli/):

```bash
arduino-cli core install arduino:avr
```

```bash
arduino-cli lib install Servo
```

```bash
arduino-cli compile --upload -b arduino:avr:uno -p /dev/ttyACM0 firmware/sorting_arm
```

Open the serial monitor at **115200 baud, newline line ending**. You should see:

```
EVT READY SortingArm fw=1.0.0 cal=DEFAULT
```

### 2. Teach the positions (once per build)

The arm ships with **placeholder** waypoints. Jog the arm to each position and store it:

```bash
cd host && pip install -e .
```

```bash
python -m sortarm console --port /dev/ttyACM0
```

```
arm> GOTO PICK              # start near the pick station
arm> s -5                   # shoulder down 5°   (b/s/e/g = base/shoulder/elbow/gripper)
arm> here PICK              # = CAL HERE PICK
arm> ...                    # repeat for PICK_APPROACH, R/G/B_APPROACH, R/G/B_PLACE, HOME
arm> CAL SAVE               # write everything to EEPROM
arm> SORT R                 # test a full cycle
```

Step-by-step guide: [docs/calibration.md](docs/calibration.md)

### 3. Sort

```bash
python -m sortarm run --port /dev/ttyACM0 --camera 0
```

The host waits until an object's colour has been stable for 5 frames. It then sends `SORT R`, `SORT G` or `SORT B`, ignores the camera until the arm reports `EVT DONE`, and logs each object to `sort_log.csv`.

No hardware? `python -m sortarm run --dry-run` runs the vision loop against a simulated arm.

### Drive it from anything

The firmware does not need the Python host. Any program that can write a line to a serial port can sort:

```
> SORT G
< OK SORT G
< EVT DONE SORT G 1
```

The full command set (`PING`, `STATUS`, `POSE`, `HOME`, `GOTO`, `MOVE`, `JOG`, `GRIP`, `SORT`, `SPEED`, `STOP`, `VERBOSE`, `CAL …`) is described in [docs/protocol.md](docs/protocol.md). The single letters `R`, `G` and `B` used by the original project still work.

## Develop and test without a board

The firmware core (`firmware/sorting_arm/src/`) does not include `Arduino.h`. The UNO sketch and the desktop builds compile exactly the same code.

```bash
make -C firmware test        # 27 unit tests: timing, sync, speed limits, protocol, EEPROM, STOP …
```

```bash
make -C firmware sim && printf 'VERBOSE ON\nSORT B\n' | firmware/build/arm_sim
```

```bash
cd host && pip install -e ".[dev]" && pytest
```

CI runs all three suites and also compiles the sketch for the UNO with `arduino-cli`.

## Design highlights

- **Synchronised joints.** One shared quintic time-scaling drives every joint. The duration is set by the slowest joint, so no servo ever exceeds its speed limit and all of them finish together.
- **Non-blocking firmware.** A 50 Hz control tick and a state machine replace `delay()` chains, so the UART keeps answering during motion and `STOP` freezes the arm immediately.
- **Safe by default.** Per-joint mechanical limits reject out-of-range commands. Servos are attached one at a time, already at the HOME pulse width, so the arm doesn't jump at power-up. Calibration is CRC-checked, and corrupt EEPROM data falls back to defaults.
- **Hand-taught, persistent calibration.** `CAL HERE <waypoint>` captures the current pose and `CAL SAVE` stores it, so no reflashing is needed to re-teach a bin.
- **Testable.** The hardware is reached through three small interfaces (servo output, storage, serial output). Tests and the simulator swap in fakes.

## Known limitations

- The specification figures (400 g payload, ~250 g grip force, 23 cm reach) come from the project report and were not re-measured for this repository.
- The default waypoints in `Calibration.cpp` are placeholders for a generic layout. Every physical build has to be taught (see step 2).
- The servos are open-loop hobby servos with no position feedback to the controller, so repeatability depends on the servos and the frame.
- Vision expects round objects on a plain, light background under steady lighting. See [docs/vision.md](docs/vision.md) for tuning.

## Project background

This project was built for the Robotics and Automation course in the Department of Electronics and Communication Engineering at **Vellore Institute of Technology, Vellore** (November 2025).

**Team:** Yash Mehta · Sisir Lakkaraju · Adheesh Mathur · Shivendra Nirupam
**Guide:** Dr. Suraj Prakash Sahoo

The images under [`docs/assets/report/`](docs/assets/report) come from the project report. The original block diagram is preserved there, and [docs/architecture.md](docs/architecture.md) explains how it maps onto this implementation.

## License

[MIT](LICENSE)
