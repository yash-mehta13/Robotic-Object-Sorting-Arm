# Calibrating the arm by hand

Every sort cycle moves only between **taught waypoints**, so once these are set correctly each cycle for a bin repeats at exactly the same positions. Calibration happens over UART, needs no reflashing, and is stored in EEPROM.

![Workspace layout](assets/workspace-layout.svg)

## What you teach

| Waypoint | Where the arm should be |
|---|---|
| `HOME` | parked, clear of the camera's view of the pick station |
| `PICK_APPROACH` | directly above the object at the pick station, high enough to clear it |
| `PICK` | lowered so the open jaws surround the object |
| `R_APPROACH`, `G_APPROACH`, `B_APPROACH` | above each bin, high enough that a carried object clears the bin wall |
| `R_PLACE`, `G_PLACE`, `B_PLACE` | lowered into each bin, where the object is released |
| gripper `OPEN` / `CLOSED` | jaws wide enough to approach / tight enough to hold the object |

During a sort the firmware sets the gripper itself (open while approaching, closed while carrying). The gripper angle stored in a waypoint is used only by `GOTO`.

## Before you start

1. Set the joint limits in `firmware/sorting_arm/src/config.h` so that no joint can drive the linkage into its own frame or the table. Reflash if you changed them.
2. Power the servos from the external supply (see [hardware.md](hardware.md)).
3. Slow the arm down while teaching: `SPEED 40`.

## Procedure

Use the console (`python -m sortarm console --port <port>`) or any serial monitor set to 115200 baud with newline line endings.

**1. Gripper**
```
GRIP 30            # try angles until the jaws are open wide enough
CAL GRIP OPEN      # store the current gripper angle as "open"
GRIP 80            # place an object between the jaws; close until it is held firmly
CAL GRIP CLOSED    #   (do not over-squeeze: an SG90 stalling against the object heats up)
```

**2. Pick station.** Put a typical object at the pick spot.
```
GOTO PICK_APPROACH
JOG BASE +3        # console shortcut: b +3
JOG SHOULDER -4    # s -4
JOG ELBOW +6       # e +6
CAL HERE PICK_APPROACH
JOG SHOULDER -20   # lower until the open jaws surround the object
CAL HERE PICK
```

**3. Each bin.** Repeat for R, G and B:
```
GOTO R_APPROACH
...jog until the gripper is above the middle of the red bin...
CAL HERE R_APPROACH
...lower into the bin...
CAL HERE R_PLACE
```

**4. Home.** Move the arm somewhere out of the camera's view of the pick station, then:
```
CAL HERE HOME
```

**5. Save and verify.**
```
CAL SAVE
CAL DUMP           # keep this output: it is your calibration backup
SPEED 100
VERBOSE ON
SORT R             # watch a full cycle; repeat for G and B
```

If a segment looks wrong, `STOP` freezes the arm. `CAL LOAD` throws away unsaved edits, and `CAL RESET` returns to the defaults.

## Restoring a backup

`CAL DUMP` prints lines such as `CAL R_PLACE 92 64 117 85`. You can replay them with `CAL SET`:

```bash
python -m sortarm send --port /dev/ttyACM0 \
  "CAL SET R_PLACE 92 64 117 85" "CAL SET G_PLACE 131 63 118 85" "CAL GRIP 38 86" "CAL SAVE"
```

## Tips

- Teach `*_APPROACH` points high. The straight joint-space path between two waypoints doesn't always keep the gripper at a constant height, so give it some clearance.
- With a heavy object, teach `PICK` and `*_PLACE` while holding that object. The shoulder sags slightly under load.
- If one bin keeps missing by the same amount, re-teach only that bin's two waypoints. The others aren't affected.
- Re-teach after any mechanical change, such as re-seating a servo horn or replacing a servo.
