# Changes on branch `brake-fixes`

This branch builds on the `px4` branch. Everything here was tested on the real JN-10 (PX4, Pi
Zero 2 W, CUAV PW-Link) on the bench with the props off, and in PX4 SITL. The brake has **not**
been tested in flight yet. PX4 refuses to arm because the optical-flow sensor is faulty
("horizontal velocity unstable"), and Collision Prevention only works in Position mode.

Run the tests from the repo root:

```sh
. companion/.venv/bin/activate
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q \
  companion/j10_shm_protocol/tests companion/tests companion/cv_node/tests
```

## 1. Settings that changed (read this first)

| What | Before | Now | Why |
|---|---|---|---|
| Brake distance (`brake_distance_m`, bridge `obstacle_failsafe_distance_m`) | 1.5 m | **1.0 m** | Fly closer in aisles |
| FC `CP_DIST` | 1.6 | **1.1** (already set on JN-10) | Must be brake distance + 0.1 or PX4 creeps forward |
| FC `CP_GO_NO_DATA` | 0 | **1** (already set) | Front-only camera |
| Person model | SSD-MobileNet-v1 | **SSDLite-MobileDet** (`j10-fetch-model`) | The old model called a backpack and clothes "person" |
| Person cut-off (`detect_score_threshold`) | 0.5 | **0.58** | On JN-10: person 0.59–0.77, backpack 0.45–0.55 |
| Detection rate | 2 Hz | **1 Hz**, and skipped while the picture hasn't changed | Pi CPU 22.8% → 10.1% |
| Person hold (`detect_person_hold_s`) | 2 s | **3 s** | One missed inference never releases the brake |

After pulling, run **`j10-fetch-model` once on the Pi**. It downloads MobileDet and checks its
SHA-256. To use another model: `j10-fetch-model --model efficientdet_lite0` (or
`ssd_mobilenet_v1`), then set `detect_model_path` and `detect_score_threshold`.

## 2. Bug fixes

- **MAVLink 2 from the start** (`mavlink_bridge/bridge.py`). JN-10's PX4 has
  `MAV_PROTO_VER=1`, so pymavlink stayed on v1, which has no `OBSTACLE_DISTANCE` message. Every
  obstacle report failed on the real drone. SITL hid this because it speaks v2. The bug also
  affects the TELEM2 wire.
- **Bridge follows a restarted camera node.** It used to stay stuck on "camera data stale" until
  the bridge was restarted too. The readers now re-attach after 0.5 s of stale data.
- **Restarting the bridge no longer deletes the camera's shared memory.** The readers attach
  without ownership (`track=False`). Before, the bridge showed "no camera data" until the camera
  was restarted.
- **No more 0.1 s "no camera data" blips.** When a read collides with a write, the reader returns
  the last complete read. Its age still trips the staleness timeout if the writer is dead.
- **Webcam lag** (bench and laptop only). The webcam always hands out the newest frame, so
  frames are no longer about 0.5 s old.
- `run.sh` checks the model the node will actually load. Before, it was hard-coded to
  `detect.tflite`, so detection could silently switch off.

## 3. New behaviour

- **Person confirmation** (`detect_person_confirm`, on by default). A person only brakes once
  a second inference sees them in about the same place within 2 s. A one-frame false "person"
  never brakes, and a real person costs one extra inference. Unconfirmed people are logged and
  drawn orange with "?". To get the old behaviour: `J10_CV_DETECT_PERSON_CONFIRM=0`.
- **Evidence snapshots.** Each snapshot saves the annotated .jpg, the raw .png and the result
  .json, so any model can be re-run on real false alarms. `local_stream.sh` writes them to
  `~/j10_evidence` (turn it off with `EVIDENCE_DIR=`). **The frames contain people: delete them
  after tests.**
- **Camera watchdog.** If the camera delivers no frame for 5 s (`camera_stall_timeout_s`), the
  camera node exits with code 3 instead of hanging (the Pi camera "frontend has timed out"
  fault). Meanwhile the bridge brakes on the stale data.
- **Brake data for the phone app** (`mavlink_bridge/app_broadcast.py`, `app_broadcast`).
  `OBSTACLE_DISTANCE` (5 Hz) and the brake reason (`STATUSTEXT`) are broadcast on their own
  port, never 14550. The reason is repeated every 2 s because the PW-Link drops packets. The
  bridge also sends `VIDEO_STREAM_INFORMATION` with the Pi's video URL (`app_video_url`), so
  the app knows where to play from. Broadcasting is off by default; `pwlink.sh bridge` sets
  `192.168.4.255:14551`.
- **Video from the same camera** (`video_stream_port`, `cv_node/video_stream.py`). Only one
  program can open the Pi camera, so the camera node now also feeds the hardware H.264 encoder.
  Vision uses a 320x240 low-res copy.

## 4. New Pi scripts (`tools/pi/`)

| Script | What it does |
|---|---|
| `pwlink.sh wifi\|bridge\|undo\|status` | Runs the bridge over the PW-Link WiFi (`udpin:0.0.0.0:14550`, 10 Hz), with no cable to the FC. **Bench only**: a WiFi gap with `CP_GO_NO_DATA=1` means no brake. Fly on the TELEM2 wire (`MAV_1_CONFIG=102`, 921600). It refuses to start a second bridge. |
| `local_stream.sh` | MediaMTX + camera node + ffmpeg relay. The phone or app plays `http://<Pi>:8889/jn10/whep`. Defaults: 0.8 Mbit/s at 15 fps (1.2 Mbit/s with a viewer lost 31% on the PW-Link). Every part restarts itself if it dies. It also writes a health log (temperature, throttle flags, load) every 5 s to `~/j10_health.log`. |
| `shm_stream.sh` | Same camera stream, relayed to the SHM MediaMTX server instead (needs `~/jn10-stream.env`). |
| `view_server.py` | Small annotated MJPEG view for bench checks (`debug_view_path`). Off by default. |

## 5. Measured on JN-10

- **Pi load:** about 10% CPU with a still view and about 12% with someone moving (was 22.8%).
  With the local stream it is about 20% at about 62 °C. The detector pauses at 75 °C.
- **Brake latency:** brake data reaches PX4 in a median of 17 ms (worst 70 ms) with the stream
  running.
- **Person detection:** MobileDet at 0.58 caught 93% of person frames (longest miss about
  0.5 s, well inside the 3 s hold). EfficientDet-Lite0 at 0.65 caught 75%, with a 3.5 s miss.
  Detected from about 1.8 m. Distance estimates are within ±0.3–0.4 m. Very close up the
  detector misses, but the "blank view" brake takes over with no gap.
- **Self-healing:** a live camera "frontend timed out" fault recovered by itself (watchdog →
  restart → the bridge re-attached).

## 6. Still open

- The brake has not been flight-tested. It needs a working optical-flow sensor (Position mode)
  and GPS or flow outdoors.
- Only **people** and a blank or cluttered whole view trigger the brake. There is no generic
  obstacle detection yet.
- The 0.58 cut-off leaves only a small margin over a backpack (0.55). Re-check it with more
  scenes.
- Over WiFi, PW-Link addresses swap between restarts. Don't set static IPs: the PW-Link only
  sends to its DHCP clients.
