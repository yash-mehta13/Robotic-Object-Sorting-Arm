# Firmware (Arduino UNO)

Motion-control firmware for the 4-DOF sorting arm, written in Embedded C++ for the ATmega328P.

```
sorting_arm/
├── sorting_arm.ino     board glue: Serial ↔ LineReader, Servo, EEPROM
└── src/                hardware-independent core (also built on a PC)
test/                   unit tests (make test)
sim/                    command-line simulator (make sim)
```

## Build and upload

**Arduino IDE:** open `sorting_arm/sorting_arm.ino`, select *Tools → Board → Arduino UNO*, then Upload. Servo and EEPROM are bundled with the IDE.

**arduino-cli:**

```bash
arduino-cli core install arduino:avr && arduino-cli lib install Servo
```

```bash
arduino-cli compile --upload -b arduino:avr:uno -p /dev/ttyACM0 sorting_arm
```

Then open a serial monitor at 115200 baud with newline line endings and type `HELP`.

## Configure

Everything specific to the build lives in [`sorting_arm/src/config.h`](sorting_arm/src/config.h):

| Setting | Default | Meaning |
|---|---|---|
| `kServoPins` | D3, D5, D6, D9 | base, shoulder, elbow, gripper |
| `kPulseMinUs` / `kPulseMaxUs` | 544 / 2400 µs | pulse widths for 0° / 180° |
| `kJointMinDeg` / `kJointMaxDeg` | 0–180, 15–165, 15–165, 10–110 | mechanical limits (out-of-range commands are rejected) |
| `kMaxSpeedDegPerS` | 90, 60, 90, 150 | peak joint speed at `SPEED 100` |
| `kLoadedSpeedScale` | 0.6 | extra slow-down while carrying the object |
| `kControlPeriodMs` | 20 | 50 Hz control tick |

The positions themselves are not configured here. You teach them at run time; see [../docs/calibration.md](../docs/calibration.md).

## Test without hardware

```bash
make test
```

```bash
make sim
printf 'VERBOSE ON\nSORT G\nSTATUS\n' | ./build/arm_sim
```

The simulator runs the same `ArmController` as the board, on a virtual clock. Script lines starting with `&` are sent without waiting for the arm to finish, and `WAIT <ms>` advances the clock. For example, this stops a cycle half-way:

```bash
printf '&SORT R\nWAIT 4000\nSTOP\nPOSE\n' | ./build/arm_sim
```

`--trace out.csv` records the commanded joint angles at 50 Hz (used by `tools/plot_trajectory.py`).

Docs: [protocol](../docs/protocol.md) · [motion control](../docs/motion-control.md) · [architecture](../docs/architecture.md)
