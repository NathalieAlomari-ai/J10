# J10 PT1 — CV Node (Pi Camera Module 3)

The vision half of PT1: turns a camera frame into a `(vx, vy, vz, yaw_rate)` command and
writes it to shared memory for `mavlink_bridge` to pick up and stream to the CUAV V7 Nano.
Grid-based, non-ML, deliberately lightweight — no model to load, no GPU, no frame history
beyond one exponential-moving-average filter on the output.

This node owns exactly one job: camera → velocity command. It knows nothing about
MAVLink, Serial, or the flight controller — see [`../README.md`](../README.md) for how
the three `companion/` packages fit together, and
[`../j10_shm_protocol/README.md`](../j10_shm_protocol/README.md) for the wire contract
this node writes to.

## The heuristic

Every tick:

1. Grab a frame, convert to grayscale.
2. Crop to a region of interest (cuts out the ceiling near the top and the floor
   immediately under the drone near the bottom — neither says anything useful about
   "what's ahead").
3. Blur lightly, run Canny edge detection.
4. Split into three equal-width columns — Left / Center / Right.
5. Score each column by edge-pixel density (fraction of pixels Canny marked as an edge).
6. Steer toward whichever side reads clearest **only if** it beats Center by more than a
   hysteresis margin; otherwise go straight. If every zone reads as cluttered, stop and
   hold rather than push forward into the "least bad" option. If *no* zone has meaningful
   edges at all (a blank wall filling the view, a covered lens, a dark frame), stop too —
   "can't see anything" is unknown, not clear.
7. Smooth the output (EMA) so a single noisy frame doesn't produce a visible jerk. Stops
   skip the smoothing and land on the very next command; moving off again ramps up from
   zero.

All of this lives in `cv_node/obstacle_avoidance.py` as two pure functions
(`compute_zone_edge_densities`, `decide`) with no camera, no shared memory, and no
threading involved — see that module's docstring and `tests/test_obstacle_avoidance.py`
for the full decision table (clear center, clear side, everything blocked, razor-thin
margins, ties).

### Known limitation — read this before trusting it near anything solid

Edge density is a proxy for "close/cluttered," not a distance measurement. A **close,
blank, low-texture surface** (a plain wall dead ahead) can score as *clear* because it has
few edges, while a **distant but highly textured** floor or patterned carpet can score as
*cluttered*. This is a real, known failure mode of the heuristic, not an edge case to
patch away — it's why the BOM carries a TFmini-S and an MTF-01, and why the final safety
envelope and failsafe live in `mavlink_bridge`, independent of this node, matching the
project's standing rule that safety enforcement doesn't depend on the model/heuristic
producing the command. Treat this node's output as *a* signal, not *the*
signal, until it's fused with range data.

What the "featureless" stop (step 6) covers, and what it doesn't:

- **Covered:** a blank surface that fills the whole view, a covered lens, a dark frame.
  Before this check, all three read as "center is clear" and flew straight ahead at cruise
  speed.
- **Not covered:** a blank wall that fills only the center, with textured surroundings to
  either side. That still reads as "center is clearest" until the drone is close enough
  for the wall to fill the whole view, at which point the featureless stop catches it.
  With the standard Camera Module 3 (~66° horizontal view), a 2 m wide wall fills the
  frame at roughly 1.5 m. A narrow blank pillar may never fill it. Only a forward range
  sensor closes this gap.

The threshold was sanity-checked against frames from a real indoor flight video of the
office J10 flies in: the quietest zone in those frames scored 0.031, about 6× above the
featureless default (0.005), so normal indoor scenes don't trip it. A false trip fails in
the safe direction (the drone stops).

The requirements this node was built against also mention optical flow (time-to-contact
via flow magnitude) as an alternative — a more physically-grounded signal for exactly this
problem, but one that needs frame-to-frame feature tracking, which costs meaningfully more
CPU on a Pi Zero 2W. Left out of v1 deliberately, not by oversight: `compute_zone_edge_densities`
is the only function a `compute_zone_flow_magnitudes` sibling would need to sit next to,
without touching `decide()` or anything upstream of it, if/when that's worth the CPU
budget.

## Human detection

Optional, off by default. With `J10_CV_DETECT_ENABLED=1` the node also runs a small
object-detection model on the same camera frames, reports people it sees, and **stops the
drone when a person is in its path** (see "Person stop" below).

- **Model**: quantized SSD-MobileNet-v1 (COCO), ~4 MB, CPU-only through TFLite. See
  `cv_node/detection.py` for why this and not something in the YOLO family.
- **Own thread, own rate**: inference takes longer than a vision tick, so it runs on a
  separate thread on whichever frame is newest (`cv_node/detection_worker.py`). The 8 Hz
  command loop never waits for it.
- **Output**: a log line whenever what's in view changes; the latest result as JSON in
  `/dev/shm/j10_detections.json`; and, with `J10_CV_DETECT_SNAPSHOT_DIR` set, annotated
  JPEGs of frames that had a detection (rate-limited, capped at 200 files).
- **Other classes**: `J10_CV_DETECT_LABELS=person,chair,...` — any name in
  `models/labelmap.txt`.

### Setup

```bash
j10-fetch-model                 # one-time: downloads detect.tflite + labelmap.txt into models/
pip install ai-edge-litert      # the TFLite runtime; `tflite-runtime` on older Raspberry Pi OS
```

Check it by itself before running the node — this is also how to measure real speed and
temperature on the Pi, which nobody has done yet:

```bash
j10-detect picamera2 --max-frames 30 --save-dir /tmp/detect   # on the Pi
j10-detect 0                                                    # laptop webcam
j10-detect some_video.mp4 --every 10
```

Then run the node with it on:

```bash
J10_CV_DETECT_ENABLED=1 J10_CV_CAMERA_BACKEND=picamera2 j10-cv-node
```

### Person stop

With detection on, `cv_node/person_guard.py` checks the latest result every tick and stops
the drone (zero velocity on the very next command, no smoothing) when:

| Condition | Log line | Setting |
|---|---|---|
| A person is in the path: the center zone, plus the side zone the drone is turning into | `stopping: person ahead` | — |
| …and stays stopped this long after the last sighting (the detector misses the odd frame) | — | `J10_CV_DETECT_PERSON_HOLD_S` (default `2.0`) |
| No result newer than this (detector lagging or stuck) | `stopping: person check stale` | `J10_CV_DETECT_MAX_RESULT_AGE_S` (default `1.5`) |
| The thermal gate paused detection | `stopping: person check paused (CPU hot)` | see below |

People whose box is shorter than `J10_CV_DETECT_PERSON_MIN_HEIGHT_FRAC` (default `0.3`) of
the frame are far away and ignored. With the standard Camera Module 3 that's roughly 7.5 m
for a standing person and 5.5 m for a seated one. Lower it to stop for people further away.

The last two rows are deliberate: with detection on, the drone only moves while the
detector can vouch for its path, the same "can't see means don't move" rule as the
featureless stop. On a hot Pi that means the drone hovers until the CPU cools down. That
is the intended trade, not a bug.

`J10_CV_DETECT_PERSON_STOP=0` turns this off and keeps detection as an inspection output
only. Removing `person` from `J10_CV_DETECT_LABELS` while the person stop is on is a
startup error rather than a person stop that silently never fires.

### Keeping the Pi Zero 2W cool

The Zero 2W throttles itself at 80 °C and has 512 MB of RAM, so detection is built to stay
well inside both:

- **Rate ceiling** — `J10_CV_DETECT_MAX_RATE_HZ` (default `2`). The detection thread
  idles between inferences rather than running back-to-back.
- **Two of four cores** — `J10_CV_DETECT_THREADS` (default `2`).
- **Thermal gate** — inference stops at `J10_CV_DETECT_TEMP_PAUSE_C` (default `75`) and
  resumes at `J10_CV_DETECT_TEMP_RESUME_C` (default `68`). Obstacle avoidance keeps
  running throughout; the status JSON reports `thermal_paused: true`. With the person stop
  on, the drone hovers until detection resumes (see "Person stop").

The OS matters as much as the code. Use **Raspberry Pi OS Lite (64-bit)** — no desktop —
and run the services directly under systemd. Docker is the wrong trade on this board: the
daemon alone takes a meaningful share of 512 MB, and it complicates camera (`libcamera`)
and UART access for no benefit a venv doesn't already give.

## Braking under RC

JN-10 is flown by a pilot on RC. In the pilot's modes PX4 ignores the velocity
commands above (those only count in OFFBOARD), so the stops above do nothing for an RC
flight on their own. This is what does: cv_node also reports **what it sees ahead, as
distances**, and the bridge sends them to the FC as MAVLink `OBSTACLE_DISTANCE`.
PX4's **Collision Prevention** then **limits the pilot's stick input in Position mode** so
the drone stops short of the obstacle. The pilot keeps every other direction and can
always back away.

| cv_node sees | Reported to the FC as | Ground station shows |
|---|---|---|
| A person | An obstacle at their estimated distance, in their direction | `JN10 brake: person ahead` |
| Blank view (blank wall up close, covered lens, dark) | An obstacle at `brake_distance_m` (just inside `CP_DIST`) across the whole view | `JN10 brake: can't see (blank view)` |
| Edges everywhere | The same | `JN10 brake: obstacle ahead` |
| Detector lagging or paused (CPU hot) | The same | `JN10 brake: person check unavailable` |
| cv_node not running, or its data stale (the bridge decides this) | The same | `JN10 brake: no camera data` / `camera data stale` |
| Nothing | Clear | `JN10: path clear` |

On by default (`J10_CV_RC_BRAKE_ENABLED`, `J10_BRIDGE_RC_BRAKE_ENABLED`). The logic is in
`proximity.py`; how far away a person is comes from the size of their box (one camera,
so it's an estimate). It only covers what the camera sees: **straight ahead, about 53
degrees wide.** Sideways, backwards, up and down are not covered.

### Flight controller parameters (PX4)

Set these in QGroundControl (Vehicle Setup → Parameters), then reboot the FC. Full list,
including indoor flight without GPS: [`docs/fc_setup.md`](../../docs/fc_setup.md).

| Parameter | Value | Why |
|---|---|---|
| `CP_DIST` | `1.6` | Stop this far from an obstacle. **Must be `J10_CV_BRAKE_DISTANCE_M` + 0.1** (default 1.5 → 1.6): see `docs/fc_setup.md` for why. `-1` = off |
| `CP_GO_NO_DATA` | `1` | The camera only covers ahead. With `0`, PX4 also refuses to move sideways/backward, where it has no data |
| `CP_GUIDE_ANG` | `0` | Stop at the obstacle, instead of sliding along it |
| `CP_DELAY` | `0.4` (default) | Sensor + bridge delay PX4 allows for. Raise it if the drone stops late |

**Fly in Position mode.** That's the only mode Collision Prevention works in, and it
needs the optical flow (MTF-01) holding position well first. **Altitude and Stabilized
have no braking at all**: they're the pilot's way out if the braking ever gets in the way
(camera broken, a false brake that won't clear).

PX4 arms without obstacle data, but in Position mode it then **won't move horizontally
at all** ("No obstacle data, not moving") and switches to Hold after 5 s. Start the
bridge first. The bridge sends "can't see" even with cv_node down, so the drone can still
back away and fly sideways, but it won't advance until the camera works.

### Camera field of view

Distances and directions depend on `camera_hfov_deg` / `camera_vfov_deg` (53 x 41 deg)
being right. To check the horizontal one: stand something 2 m in front of the camera
and move it sideways until it just leaves the picture. If it leaves at `x` m to the
side, the field of view is `2 x atan(x / 2)`. 1.0 m means 53 deg.

### Tuning

| Setting | Default | |
|---|---|---|
| `J10_CV_BRAKE_DISTANCE_M` | 1.5 | Where "can't see"/"blocked" is reported. Keep 0.1 under `CP_DIST` |
| `J10_CV_PROXIMITY_MAX_M` | 10 | A person estimated farther than this is ignored |
| `J10_CV_PERSON_HEIGHT_M` | 1.7 | Someone shorter (seated, a child) reads as farther: lower it to brake earlier for them |
| `J10_BRIDGE_OBSTACLE_STALE_TIMEOUT_S` | 0.4 | Scan older than this: the bridge reports "can't see" |

## Product scanning

The end goal for the CV in a warehouse: fly past the shelves, read the code on each
product, and say which are expired. `j10-scan` is that, as a standalone tool for now. It
doesn't steer and doesn't touch the bridge, so it runs alongside `j10-cv-node` or on its
own while the pilot flies by RC.

```bash
pip install zxing-cpp          # once; test1.sh does this
j10-scan picamera2 --products products.csv --log scans.jsonl --save-dir scans/
```

```
EXPIRED   Orange juice  exp 2025-01-01 (-696 d)  batch AB123  [DataMatrix]
OK        Milk 1L  exp 2027-03-01 (+93 d)  [EAN13]
NO DATE   SHELF-A3  no expiry date  [QRCode]
```

**No neural network.** Barcode decoding is classic computer vision (find the code's
finder pattern, sample it, check its error correction), so it's light enough for the Pi
Zero 2W and a code that decodes is practically never misread. About 30 ms per 1280x720
frame on a laptop; expect roughly 10x that on the Pi. Measure it: the last line of
`j10-scan` gives the median.

### What it reads

| Code | Where the expiry comes from |
|---|---|
| **Data Matrix / QR** (the small square code), GS1 | **Inside the code** (GS1 AI 17, or AI 15 best-before). Nothing else needed |
| **EAN-13 / UPC** (striped retail barcode) | Only a product number. The expiry comes from the product list |
| Anything else (Code 128, QR with a URL...) | The product list, matched by the code's text |

GS1 is the standard behind these codes: `(01)09501101530003(17)261031(10)AB123` is
product 09501101530003, expiring 2026-10-31, batch AB123. Parsing is in `gs1.py`; the
expired / expiring / ok decision in `inventory.py`. The date inside the code wins over
the list, because it's the date of that item's batch.

### The product list

A CSV, as Excel saves it:

```csv
code,name,expiry
5901234123457,Milk 1L,2027-03-01
9501101530003,Orange juice,
```

`expiry` (YYYY-MM-DD) may be blank when the codes carry it. `code` can be written with
or without leading zeros: an EAN-13 in the list matches the same product read from a
14-digit GS1 code.

### Options worth knowing

| Option | Default | |
|---|---|---|
| `--warn-days` | 30 | "expiring soon" this many days ahead |
| `--repeat-s` | 10 | The same code in view for many frames is one report; it's reported again only after this long out of view |
| `--width` / `--height` | 1280 x 720 | Higher reads smaller or farther codes, slower. Codes need ~2 pixels per module |
| `--no-autofocus` | off | Autofocus is on: Camera Module 3's lens is otherwise fixed, and a label 30 cm away comes out too soft |
| `--backend` | auto | `zxing` or `opencv`. Without zxing-cpp it falls back to OpenCV, which **can't read Data Matrix** |

`--log` appends one JSON object per line (`status`, `expiry`, `days_left`,
`product_id`, `name`, `batch`, ...), flushed per report: this is what a dashboard
reads. zxing-cpp ships prebuilt for **64-bit** Raspberry Pi OS only; `uname -m` should
say `aarch64`.

## Live video to the SHM dashboard

The drone's camera on the SHM screen, through **the same media server the DJI drones
use**. A DJI drone's RC pushes RTMP to `rtmp://<UAT server>:1935/<drone serial>`; JN-10's
Pi pushes to `rtmp://<UAT server>:1935/<JN-10's stream name>`. mediamtx then serves it
like any other stream:

```
Pi camera ─► hardware H.264 ─► RTMP ─► mediamtx (UAT) ─┬─ WebRTC  <server>:8889/<name>  ─► SHM live view
                                                         └─ HLS     <server>:8888/<name>/index.m3u8 ─► AI
```

**One camera, two jobs.** Only one program can open the camera, and the CV node has it,
so the CV node streams (`stream.py`). Each exposure, the camera's ISP makes a 960x720
image for the Pi's hardware H.264 encoder and a 320x240 copy for obstacle avoidance and
detection. Both are 4:3 from the same sensor crop, so `camera_hfov_deg` doesn't change.
The CPU cost is small: the encoding is in hardware, and ffmpeg only repackages it as RTMP
(`-c copy`).

**It never gets in the way of flying.** If the WiFi drops or the server goes away, a
background thread reconnects with a growing pause (5 s up to 60 s), and a stream that
can't start is logged, never raised into the vision loop.

**Setup** (TESTING.md step 7): the server and its publish login go in
`~/jn10-stream.env` on the Pi, which `run.sh` reads. They never go in git, and the
password is never logged.

| Setting | Default | |
|---|---|---|
| `J10_CV_STREAM_URL` | (off) | `rtmp://<server>:1935`. Empty = no stream |
| `J10_CV_STREAM_NAME` | `jn10-<Pi serial>` | The stream's name on the server. Must not clash with a DJI drone's serial (two streams on one name cut each other off). `j10-stream --print-name` shows it |
| `J10_CV_STREAM_USER` / `_PASS` | (none) | mediamtx's publish login, sent as `?user=...&pass=...` |
| `J10_CV_STREAM_WIDTH` / `_HEIGHT` | 960 x 720 | Keep it 4:3, like the CV's 320x240 |
| `J10_CV_STREAM_FPS` | 25 | Also the keyframe interval: a viewer joining waits at most 1 s |
| `J10_CV_STREAM_BITRATE_KBPS` | 2000 | About 2 Mbit/s of WiFi |

`j10-stream` (`./run.sh stream`) is a quick test without the CV node: `rpicam-vid` piped
into ffmpeg, the camera straight to the server. Needs `sudo apt install ffmpeg`
(`test1.sh` offers it).

Showing the stream in the SHM screen and linking it to the drone is the backend's job:
send it the stream name.

## Layout

```
cv_node/
├── pyproject.toml              # installable as `j10-cv-node`
├── requirements.txt            # plain pip install alternative (dev machine / CI)
├── cv_node/
│   ├── config.py                # CVNodeConfig — env-var configurable
│   ├── obstacle_avoidance.py    # the heuristic: pure functions, no I/O
│   ├── smoothing.py             # EmaSmoother — output smoothing, its own tiny class
│   ├── camera.py                # FrameSource: PiCamera2Source / OpenCVCameraSource / SyntheticFrameSource
│   ├── node.py                  # CVNode — wires camera -> obstacle_avoidance -> j10_shm_protocol
│   ├── detection.py             # Detector / TFLiteDetector / parse_ssd_outputs
│   ├── detection_worker.py      # DetectionWorker — background thread, rate ceiling, thermal gate
│   ├── detection_output.py      # DetectionPublisher — log, status JSON, snapshots
│   ├── person_guard.py          # PersonGuard — a person in the path stops the drone (OFFBOARD)
│   ├── proximity.py             # ProximityBuilder — what's ahead, as distances, for RC braking
│   ├── detect_cli.py            # `j10-detect` — run the detector by itself
│   ├── fetch_model.py           # `j10-fetch-model` — download the model into models/
│   ├── barcode_reader.py        # Barcode / ZXingReader / OpenCVReader — decode product codes
│   ├── gs1.py                   # parse_gs1 — product ID, batch, expiry out of a GS1 code
│   ├── inventory.py             # check_product — expired / expiring soon / ok
│   ├── scan_cli.py              # `j10-scan` — read products, report, log for a dashboard
│   ├── stream.py                # Streamer + `j10-stream` — live video to the SHM media server
│   └── __main__.py              # `j10-cv-node` console script
└── tests/                       # pytest — no camera or hardware required
```

## Installing on the Pi

`opencv-python-headless` and `picamera2` are both a bad time to `pip install` on a Pi Zero
2W: OpenCV's wheel is a slow, RAM-heavy build if piwheels doesn't have a prebuilt one for
your exact OS/Python combination (512 MB of RAM is not much headroom for a C++ compile),
and `picamera2` isn't pip-installable at all in the usual sense — it's tied to
`libcamera`'s system bindings and ships as the `python3-picamera2` **apt** package on
Raspberry Pi OS. Use apt for both, and let a `--system-site-packages` venv see them:

```bash
sudo apt update
sudo apt install -y python3-opencv python3-picamera2 python3-numpy

python3 -m venv --system-site-packages companion/cv_node/.venv
source companion/cv_node/.venv/bin/activate

# j10_shm_protocol still comes from this checkout, same as mavlink_bridge:
pip install -e ../j10_shm_protocol
# --no-deps: opencv/numpy/picamera2 are already on the system site-packages path above;
# letting pip resolve them normally would try to build/download them anyway.
pip install -e . --no-deps
```

On a dev machine (no Pi, bench-testing the vision logic with a laptop webcam instead), a
plain install is fine — real wheels exist for desktop platforms:

```bash
cd companion/cv_node
python3 -m venv .venv && source .venv/bin/activate
pip install -e ../j10_shm_protocol
pip install -e ".[dev]"
```

## Running it

```bash
pytest -v tests                          # no camera, no hardware required

# bench-test against a laptop webcam before touching the Pi Camera Module 3:
J10_CV_CAMERA_BACKEND=opencv j10-cv-node

# the real thing, on the Pi:
J10_CV_CAMERA_BACKEND=picamera2 j10-cv-node
```

Use the `pytest` / `j10-cv-node` commands, not `python -m pytest` / `python -m cv_node`,
while your shell is inside this directory — same reason as `companion/mavlink_bridge`: see
[`../README.md`](../README.md) "Running it" and the `[tool.pytest.ini_options]` comment in
this package's `pyproject.toml`. `companion/cv_node/` (this package's project root) would
otherwise shadow the real, pip-installed `cv_node`.

To see it feeding the bridge for real: run `j10-cv-node` in one terminal and
`j10-mavlink-bridge` (from `companion/mavlink_bridge`) in another, pointed at the same
`shm_name` (the default, `j10_cv_cmd`, matches on both sides already) — no `cv_stub.py`
needed once this node exists; that stub was always meant to be replaced by this package,
not extended alongside it.

## Tuning

Every threshold lives in `CVNodeConfig` (`cv_node/config.py`), overridable via `J10_CV_*`
env vars — none of the defaults are calibrated against a real camera or a real indoor
space, they're reasonable starting points. In particular:

- **`blocked_density_threshold`** (default `0.12`) and **`clear_margin`** (default `0.02`)
  depend entirely on your lens, lighting, and what texture your test space actually has.
  Point the camera at a real "open" hallway and a real "blocked" obstacle, log the raw
  `ZoneDensities` (`log_level=DEBUG`), and set these from what you actually see — don't
  fly on the defaults. One early data point: in two of eight phone frames of the J10
  office, even the quietest zone scored 0.10, close to the `0.12` blocked threshold, so
  busy offices may trip "blocked" more than expected. Re-check with the
  drone's own camera before raising it.
- **`featureless_density_threshold`** (default `0.005`) — below this in *every* zone, the
  node stops instead of reading the frame as clear. Keep it well under the densities a
  real open hallway produces in your space; a false trip only stops the drone.
- **`write_rate_hz`** (default `8.0`) is a target, not a measured number — profile Canny +
  blur at your actual `frame_width`/`frame_height` on the real Pi Zero 2W before trusting
  it. It's deliberately well under `mavlink_bridge`'s 20 Hz setpoint rate, a two-rate
  cascade: the slow layer decides direction, the fast layer (the
  bridge) guarantees the FC always has a fresh, bounded command regardless of how long a
  vision tick takes — including if this node stalls, in which case the bridge's own
  staleness failsafe takes over without this node having to do anything special.
- **Camera mount orientation** — `obstacle_avoidance.decide()` assumes the image's left
  column is the vehicle's left (forward-facing, unmirrored mount). A flipped or rotated
  mount silently inverts every turn decision; verify this on the bench (wave a hand on one
  side, confirm the logged `chosen_zone` and the sign of `yaw_rate` match) before flying.
