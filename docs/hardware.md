# Hardware

<p align="center"><img src="assets/report/robotic-arm.png" alt="4-DOF servo arm" width="340"></p>

## Specifications (from the project report)

| | |
|---|---|
| Axes | 4 + gripper (base rotation, lift, extension, clamp) |
| Payload | 400 g |
| Grip force | ~250 g |
| Maximum reach | 23 cm |
| Operating voltage | 5–6 V DC |
| Controller | Arduino UNO, ATmega328P @ 16 MHz |

## Bill of materials

| Qty | Part | Used for |
|---|---|---|
| 1 | Arduino UNO R3 (or compatible) | motion controller |
| 2 | MG995 metal-gear servo | J0 base, J1 shoulder (carry the load) |
| 2 | SG90 micro servo | J2 elbow, J3 gripper |
| 1 | 4-DOF laser-cut arm kit with claw gripper (acrylic or wood) | mechanism |
| 1 | 5–6 V DC supply, ≥ 3 A (e.g. a 6 V / 3 A adapter or a 5 V UBEC) | servo power |
| 1 | 1000 µF / 10 V electrolytic capacitor | smooths servo current spikes |
| 1 | Screw-terminal or servo breakout board | power distribution |
| 1 | USB webcam (the project used a Logitech PN 960-000748, 640 × 480 video) | overhead camera for vision sorting |
| 1 | USB A–B cable | PC ↔ UNO |
| – | Jumper wires | signals and ground |

## Wiring

![Wiring diagram](assets/wiring.svg)

| Joint | Servo | Signal pin | Power |
|---|---|---|---|
| J0 Base | MG995 | **D3** | external + |
| J1 Shoulder | MG995 | **D5** | external + |
| J2 Elbow | SG90 | **D6** | external + |
| J3 Gripper | SG90 | **D9** | external + |
| – | – | **GND** | tied to the external supply's − |

To change pins, edit `kServoPins` in `firmware/sorting_arm/src/config.h`. On the UNO the Servo library uses Timer1, so `analogWrite()` stops working on D9 and D10. This firmware doesn't need `analogWrite()`.

## Power

The arm draws far more current than the UNO can supply:

| Servo | Typical moving current | Stall current |
|---|---|---|
| MG995 | 0.5–0.9 A | ≈ 1.2–1.5 A |
| SG90 | 0.1–0.25 A | ≈ 0.65 A |

- Power the servos from a **separate** supply rated for **at least 3 A**, which covers both MG995s stalling briefly at the same time.
- **Connect the grounds** of the supply and the UNO. Without a common ground the PWM signal has no reference and the servos jitter.
- Put the 1000 µF capacitor across the supply rails close to the servos.
- The firmware attaches the servos one at a time (150 ms apart), already set to the HOME pulse width. This spreads out the start-up current and avoids a jump at power-on.

## Servo pulse calibration

The firmware maps 0–180° onto 544–2400 µs (the Servo library default) for each joint. If a servo doesn't reach its full range, or buzzes at an end stop, adjust `kPulseMinUs` / `kPulseMaxUs` for that joint in `config.h`. Mechanical end stops belong in `kJointMinDeg` / `kJointMaxDeg`. Commands outside those ranges are rejected.

## Speed limits

`kMaxSpeedDegPerS` (default 90 / 60 / 90 / 150 °/s) is set far below the servos' no-load speeds (MG995 ≈ 300 °/s, SG90 ≈ 600 °/s). Under a 400 g load a servo slows down. If you command it faster than it can actually move, it lags behind the target, and the joints lose sync. With these margins every joint tracks its target and all of them finish together. Segments that carry the object run at a further 60 % (`kLoadedSpeedScale`).
