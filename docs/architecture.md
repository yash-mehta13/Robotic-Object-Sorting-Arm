# Architecture

The system has three layers. Each one owns a single decision:

| Layer | Runs on | Decides | Code |
|---|---|---|---|
| Vision host | PC (Python + OpenCV) | **which** bin an object goes to | `host/sortarm` |
| Motion firmware | Arduino UNO (Embedded C++) | **how** the arm gets there | `firmware/sorting_arm` |
| Mechanism | 4 servos + frame | physical motion | see [hardware.md](hardware.md) |

![System architecture](assets/system-architecture.svg)

The two computers share a single, narrow interface: newline-terminated ASCII over UART at 115200 baud ([protocol.md](protocol.md)). The host never sends joint angles during a sort. It sends `SORT R`, and the firmware runs the whole calibrated trajectory on its own. This keeps timing-critical work on the microcontroller, where USB latency and PC scheduling can't disturb it.

## From the report's block diagram to this implementation

The project report shows this block diagram (Fig. 01):

<p align="center"><img src="assets/report/block-diagram-original.png" alt="Original block diagram from the project report" width="420"></p>

Here is how each block maps onto the build:

| Report block | In this implementation |
|---|---|
| PC | Vision host (`python -m sortarm run`) |
| RS 232 | The UNO's on-board USB-to-UART bridge (ATmega16U2). The UART is TTL-level, so no RS-232 transceiver is needed |
| 16 MHz crystal, power-on reset | Already on the UNO board |
| ATmega328 | Runs `sorting_arm.ino` |
| Motor driver → Motor (×3) | **Four** hobby servos. Each has its own driver electronics, so the ATmega328P drives the signal pins directly with PWM. Power comes from a separate 5–6 V supply |

## Firmware structure

```
firmware/sorting_arm/
├── sorting_arm.ino        board glue: Serial, Servo, EEPROM  (the only Arduino-specific file)
└── src/
    ├── config.h           pins, pulse ranges, joint limits, speed limits, timing
    ├── Pose.h             joint-space pose + range checks
    ├── SyncMove.*         synchronised quintic interpolation between two poses
    ├── SortSequencer.*    9-segment pick-and-place state machine
    ├── Calibration.*      taught waypoints, defaults, EEPROM image with CRC-8
    ├── LineReader.h       UART bytes → lines
    └── ArmController.*    command parser, modes, 50 Hz control tick
```

```mermaid
flowchart LR
    RX[Serial RX] --> LR[LineReader]
    LR -->|line| AC[ArmController]
    AC -->|SORT b| SQ[SortSequencer]
    AC -->|MOVE / JOG / GOTO / HOME / GRIP| SM1[SyncMove]
    SQ --> SM2[SyncMove]
    CAL[(Calibration<br/>EEPROM)] --> AC
    CAL --> SQ
    SM1 --> TICK[50 Hz tick]
    SM2 --> TICK
    TICK --> SD[ServoDriver] --> PWM[Servo PWM ×4]
    AC -->|OK / ERR / EVT| TX[Serial TX]
```

### Hardware abstraction

`ArmController` reaches the outside world only through three interfaces:

```cpp
class ServoDriver      { virtual void write(uint8_t joint, float deg) = 0; };
class CalibrationStore { virtual bool load(uint8_t*, size_t) = 0; virtual bool save(const uint8_t*, size_t) = 0; };
class Output           { virtual void writeLine(const char*) = 0; };
```

On the UNO these map to `Servo::writeMicroseconds`, `EEPROM.update` and `Serial.println`. In the [unit tests](../firmware/test) and the [simulator](../firmware/sim) they are fakes driven by a virtual millisecond clock. That's how the tests can assert things like "no joint ever exceeds its speed limit during a sort cycle" or "STOP freezes the pose" without a board.

### Main loop

```
loop():
    while bytes available:  LineReader → ArmController::handleLine()   (never blocks)
    ArmController::update(millis())                                    (acts every 20 ms)
```

`update()` runs once per 20 ms servo frame:

| Mode | Each tick |
|---|---|
| `IDLE` | re-send the held pose |
| `MOVING` | sample the active `SyncMove`. When it finishes, emit `EVT DONE MOVE` |
| `SORTING` | advance the `SortSequencer` (moves and dwells). When the cycle completes, emit `EVT DONE SORT <bin> <count>` |

No `delay()` appears outside `setup()`, so `STATUS`, `POSE` and `STOP` get answers even in the middle of a cycle.

### Memory footprint

The firmware uses no heap and keeps all state in fixed-size members: 9 calibrated poses, two moves and a 64-byte line buffer. Command and reply strings stay in flash (`ARM_PSTR`, see `src/pgm.h`) instead of being copied into SRAM at boot.

Built with avr-gcc 7.3 (the Arduino IDE toolchain) for `arduino:avr:uno`:

| | Used | Of | |
|---|---|---|---|
| Flash | 16 994 B | 32 256 B | 52 % |
| SRAM (static) | 970 B | 2 048 B | 47 %, leaving about 1 KB for the stack |

CI prints these numbers on every build.

## Host structure

```
host/sortarm/
├── vision.py    grayscale → median blur → HoughCircles → patch-mean BGR → classify
├── colors.py    HSV thresholds from the report (no OpenCV needed)
├── sorter.py    StableColour debouncer + SortingSession (detect → SORT → wait for DONE)
├── link.py      ArmLink protocol client (OK/ERR replies, buffered EVT events)
├── fake.py      simulated arm for --dry-run and tests
├── logger.py    CSV log of every sorted object
└── cli.py       run | colour-id | send | console | ports
```

The host is deliberately simple. It sends one command per object and then waits for `EVT DONE SORT` before it looks at the pick station again, because the arm itself passes through the camera's view during a cycle.

```mermaid
sequenceDiagram
    participant Cam as Webcam
    participant Host as Vision host
    participant FW as UNO firmware
    participant Arm as Servos
    Cam->>Host: frames
    Host->>Host: detect circle, classify "red" (5 stable frames)
    Host->>FW: SORT R
    FW-->>Host: OK SORT R
    loop 9 segments at 50 Hz
        FW->>Arm: synchronised PWM for J0–J3
    end
    FW-->>Host: EVT DONE SORT R 7
    Host->>Host: log row, re-arm detector
```
