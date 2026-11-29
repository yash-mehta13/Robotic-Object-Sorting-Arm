# UART protocol

| | |
|---|---|
| Link | USB serial (UNO on-board USB-UART), **115200 baud, 8N1** |
| Framing | one ASCII command per line, ended by `\n`, `\r` or `\r\n` |
| Case | case-insensitive (`sort r` = `SORT R`) |
| Separators | spaces, tabs or commas |
| Max line | 63 characters (longer lines get `ERR LINE_TOO_LONG`) |

Opening the port resets an UNO. Wait for the boot banner (about 2 s) before you send anything:

```
EVT READY SortingArm fw=1.0.0 cal=EEPROM     # or cal=DEFAULT if nothing valid is stored
```

## Replies and events

Every command gets **exactly one** immediate reply:

- `OK …` means the command was accepted (or the query answered)
- `ERR <reason>` means it was rejected and nothing changed

Motion finishes later and is announced asynchronously:

- `EVT DONE MOVE` comes after `HOME`, `GOTO`, `MOVE`, `JOG` or `GRIP`
- `EVT DONE SORT <R|G|B> <count>` comes after a sort cycle. `<count>` is the number of objects sorted into that bin since power-up
- `EVT STEP <R|G|B> <segment>` is sent at the start of each segment, only when `VERBOSE ON` is set

| Error | Meaning |
|---|---|
| `ERR UNKNOWN_COMMAND` | not a command |
| `ERR BAD_ARGS` | wrong number or format of arguments |
| `ERR OUT_OF_RANGE` | an angle is outside the joint's configured limits (`config.h`) |
| `ERR BUSY` | a motion or calibration command arrived while the arm is moving or sorting |
| `ERR NO_CALIBRATION` | `CAL LOAD` found no valid calibration in EEPROM |
| `ERR STORE` | EEPROM write failed |
| `ERR LINE_TOO_LONG` | line exceeded the buffer |

## Commands

### Always accepted (even while moving)

| Command | Reply | Notes |
|---|---|---|
| `PING` | `OK PONG` | link check |
| `STATUS` | `OK STATUS mode=IDLE bin=- step=- speed=100 sorted=3,1,0 cal=EEPROM` | `mode` is IDLE, MOVING or SORTING. `sorted` lists the R,G,B counts |
| `POSE` | `OK POSE 90 100 90 40` | commanded base, shoulder, elbow and gripper angles in degrees |
| `STOP` | `OK STOP` or `OK STOP HOLDING` | freezes the arm where it is and aborts the cycle. `HOLDING` means the gripper is still closed on an object |
| `SPEED <10-100>` | `OK SPEED 50` | scales every joint's speed limit for the next motions |
| `VERBOSE ON\|OFF` | `OK VERBOSE ON` | turns per-segment `EVT STEP` events on or off |
| `HELP` | `OK CMDS …` | lists the commands |

### Sorting (idle only)

| Command | Reply | Then |
|---|---|---|
| `SORT R` / `SORT G` / `SORT B` | `OK SORT R` | `EVT DONE SORT R <n>` |
| `R` / `G` / `B` | same as above | the single-letter form from the original project |

### Motion (idle only)

| Command | Example | Notes |
|---|---|---|
| `HOME` | `HOME` | go to the HOME waypoint |
| `GOTO <waypoint>` | `GOTO R_PLACE` | go to any stored waypoint (with its stored gripper angle) |
| `MOVE <b> <s> <e> <g>` | `MOVE 90 80 100 40` | synchronised move to absolute angles |
| `JOG <joint> <deg>` | `JOG SHOULDER 70` | absolute angle for one joint |
| `JOG <joint> ±<deg>` | `JOG BASE +5` | relative step. The joint can be given as `BASE`/`SHOULDER`/`ELBOW`/`GRIPPER` or `0`–`3` |
| `GRIP OPEN\|CLOSE\|<deg>` | `GRIP CLOSE` | uses the calibrated open/closed angles, or an explicit angle |

All of these reply `OK …` immediately and `EVT DONE MOVE` on arrival.

### Calibration (idle only)

Waypoint names: `HOME`, `PICK_APPROACH`, `PICK`, `R_APPROACH`, `G_APPROACH`, `B_APPROACH`, `R_PLACE`, `G_PLACE`, `B_PLACE`.

| Command | Reply | Effect |
|---|---|---|
| `CAL HERE <wp>` | `OK CAL HERE R_PLACE 92 64 117 85` | store the current pose as `<wp>` |
| `CAL SET <wp> <b> <s> <e> <g>` | `OK CAL SET R_PLACE` | store explicit angles |
| `CAL GRIP <open> <closed>` | `OK CAL GRIP 40 85` | set the gripper angles |
| `CAL GRIP OPEN\|CLOSED` | `OK CAL GRIP 40 88` | capture the current gripper angle as open or closed |
| `CAL SAVE` | `OK CAL SAVE` | write to EEPROM (survives power-off) |
| `CAL LOAD` | `OK CAL LOAD` | reload from EEPROM, discarding unsaved changes |
| `CAL RESET` | `OK CAL RESET` | restore the built-in defaults (RAM only until `CAL SAVE`) |
| `CAL DUMP` | `CAL HOME 90 100 90 40` … `CAL GRIP 40 85` then `OK CAL DUMP` | print everything |

Changes take effect immediately but are lost at power-off unless you run `CAL SAVE`.

## Example session

```
< EVT READY SortingArm fw=1.0.0 cal=EEPROM
> VERBOSE ON
< OK VERBOSE ON
> SORT B
< OK SORT B
< EVT STEP B APPROACH
< EVT STEP B DESCEND
< EVT STEP B GRIP
< EVT STEP B LIFT
< EVT STEP B TRANSFER
> STATUS
< OK STATUS mode=SORTING bin=B step=TRANSFER speed=100 sorted=0,0,0 cal=EEPROM
< EVT STEP B LOWER
< EVT STEP B RELEASE
< EVT STEP B RETRACT
< EVT STEP B HOME
< EVT DONE SORT B 1
```

## EEPROM layout

The calibration occupies 42 bytes starting at address 0:

| Offset | Size | Content |
|---|---|---|
| 0 | 2 | magic `'S' 'A'` |
| 2 | 1 | layout version (`1`) |
| 3 | 36 | 9 waypoints × 4 joints, whole degrees |
| 39 | 1 | gripper open angle |
| 40 | 1 | gripper closed angle |
| 41 | 1 | CRC-8 (poly 0x07) of bytes 0–40 |

The firmware falls back to the built-in defaults if the magic, version or CRC doesn't match, or if any stored angle is outside the joint limits.
