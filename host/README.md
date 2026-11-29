# sortarm: vision host and UART client

Python tools that run on the PC next to the arm.

```bash
pip install -e .            # or: pip install -r requirements.txt
```

| Command | What it does |
|---|---|
| `python -m sortarm run --port COM3` | webcam → detect → classify → `SORT R/G/B` → wait → log (the full system) |
| `python -m sortarm run --dry-run` | same, against a simulated arm |
| `python -m sortarm colour-id` | live colour identifier at the frame centre (from the report) |
| `python -m sortarm console --port COM3` | interactive jogging and calibration (`b +5`, `here R_PLACE`, `CAL SAVE`) |
| `python -m sortarm send --port COM3 PING "SORT R" --wait` | one-off commands |
| `python -m sortarm ports` | list serial ports |

Useful `run` options: `--camera N`, `--frames 5` (debounce), `--param2 60` (Hough sensitivity), `--min-radius/--max-radius`, `--log sort_log.csv`, `--no-window`.

## Using the client from your own code

```python
from sortarm.link import ArmLink

arm = ArmLink.open("/dev/ttyACM0")      # waits for "EVT READY"
print(arm.status())                     # {'mode': 'IDLE', 'speed': '100', ...}
count = arm.sort("G")                   # blocks until EVT DONE SORT G <n>
arm.home()
arm.close()
```

## Tests

```bash
pip install -e ".[dev]"
pytest
```

The vision tests draw synthetic scenes, and the link and sorter tests use `sortarm.fake.FakeArmPort`. No camera or board is needed.

`legacy/` holds the two original scripts from the project reports, unchanged.
