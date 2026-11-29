# Vision pipeline

The vision host is the optional front end that chooses a bin for each object. It follows the pipeline from the project report:

| # | Stage | OpenCV | Default |
|---|---|---|---|
| 1 | Capture | `VideoCapture(camera)` | camera 0 |
| 2 | Grayscale + denoise | `cvtColor(BGR2GRAY)`, `medianBlur` | kernel 5 |
| 3 | Find round objects | `HoughCircles(HOUGH_GRADIENT)` | dp 1, minDist 100, param1 100, param2 60, radius 10–200 px |
| 4 | Sample colour | mean BGR of a patch at the circle centre | patch ≈ ½ radius |
| 5 | Classify | HSV thresholds (below) | – |
| 6 | Debounce | same colour for N consecutive frames | N = 5 |
| 7 | Command | `SORT R` / `SORT G` / `SORT B`, then wait for `EVT DONE` | – |
| 8 | Log | `sort_log.csv`: time, x, y, radius, B, G, R, colour, command | – |

## Colour thresholds

The thresholds come from the report's colour identifier and use OpenCV's 8-bit HSV convention (H 0–179, S and V 0–255). They're applied in this order:

| Condition | Colour | Sorted to |
|---|---|---|
| V < 50 | black | – |
| V > 200 and S < 40 | white | – |
| S < 60 | gray | – |
| H < 10 or H > 160 | **red** | **R** |
| 10 ≤ H < 25 | orange | – |
| 25 ≤ H < 35 | yellow | – |
| 35 ≤ H < 85 | **green** | **G** |
| 85 ≤ H < 125 | **blue** | **B** |
| 125 ≤ H ≤ 160 | purple | – |

Colours without a bin are detected and shown but never sent to the arm. To add a bin, extend `COLOUR_TO_COMMAND` in `host/sortarm/colors.py` and add the waypoints and command letter in the firmware.

## Changes from the prototype

The original scripts are preserved in [`host/legacy/`](../host/legacy). The packaged version makes these fixes:

| Prototype | Now |
|---|---|
| colour of a single pixel at the centre | mean of a patch, which is far less sensitive to noise and glare |
| assumed a 640 × 480 frame (`if i[0]>=640 or i[1]>=480`) | uses the real frame size |
| `numpy.uint16` centre passed to `cv2.circle` | plain `int`s (newer OpenCV rejects unsigned arrays) |
| a command on every frame | one command per object (debounced), and only while the arm is idle |
| raw text log | CSV with a header |

## Setting up the scene

- **Background:** use a plain, light surface such as white paper. The detector works in grayscale, so a red object on a mid-grey table has almost no luminance contrast. The test suite covers this case.
- **Lighting:** use steady, diffuse light. Avoid direct sunlight and specular highlights on glossy objects.
- **Camera:** mount it overhead, looking straight down at the pick station, with the object filling about 10–30 % of the frame width.
- **Tuning:** if objects are missed, lower `--param2`, which makes the detector more permissive. If you see phantom circles, raise it. Set `--min-radius` and `--max-radius` to bracket your objects.
- `python -m sortarm colour-id` shows the live classification at the centre of the frame. Use it to check the thresholds under your lighting.
