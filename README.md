# JN-10: Indoor Inspection Drone

JN-10 is a small indoor drone for warehouses. A pilot flies it by RC.

**AI makes JN-10 safe to fly near people in a warehouse, and turns each flight into an
automatic inventory check that flags expired products on a dashboard.**

> **Testing on the drone? Start here: [TESTING.md](TESTING.md)**

## Main goals

| Goal | What it does | Code | Tested on the drone |
|---|---|---|---|
| Bridge check (Pi ↔ FC) | The Pi talks to the flight controller. If anything goes wrong, it tells it to stop | ✅ | ⏳ |
| Obstacle avoidance | Sees a wall or blocked path ahead and stops | ✅ | ⏳ |
| Human detection | Sees a person ahead and stops | ✅ | ⏳ |
| Barcode reading + expiry decision | Reads product barcodes and says expired / expiring / OK | ✅ | ⏳ |
| Dashboard | Shows the products it read on a screen | ❌ | — |
| Braking with RC | While the pilot flies, the drone brakes by itself before a person or wall | ✅ | ⏳ |

## How it works

Three programs run on the Raspberry Pi on the drone:

```
 Camera ──► CAMERA PROGRAM ──► BRIDGE ──USB──► Flight controller ──► motors
            sees obstacles      translates
            and people          + safety stop
               │
               └──WiFi, RTMP──► media server (same as DJI) ──► SHM live view + AI

 Camera ──► BARCODE READER ──► list of products (expired / OK) ──► dashboard (later)
```

| Program | Start it with | Its job |
|---|---|---|
| **Bridge** | `./run.sh bridge` | Talks to the flight controller. If the camera program freezes or crashes, it tells the flight controller to stop |
| **Camera program** | `./run.sh camera` | Looks for obstacles and people 8 times a second. Tells the flight controller what's ahead, so it brakes. Also sends the live video to the SHM dashboard, when it's set up (TESTING.md step 7) |
| **Barcode reader** | `./run.sh scan` | Reads barcodes and checks expiry dates |

**Safety rule everywhere:** if the drone can't see (camera covered, program crashed,
too dark), it **stops**. It never treats "can't see" as "the path is clear".

## Getting started on the Pi

```bash
git clone https://github.com/NathalieAlomari-ai/J10.git   # once
cd J10
./test1.sh            # installs everything; run it again whenever the code changes
./run.sh bridge       # then follow TESTING.md
```

## Where things are

| Folder / file | What's in it |
|---|---|
| [`TESTING.md`](TESTING.md) | **Step-by-step tests for the drone** |
| `test1.sh` | Installs everything on the Pi |
| `run.sh` | Starts one program |
| [`companion/mavlink_bridge/`](companion/) | The bridge |
| [`companion/cv_node/`](companion/cv_node/) | The camera program, human detection, RC brake, barcode reader |
| `companion/j10_shm_protocol/` | How the camera program and the bridge share data |
| [`docs/bench_test_guide.md`](docs/bench_test_guide.md) | The full technical test guide |
| [`docs/fc_setup.md`](docs/fc_setup.md) | Flight controller settings (indoor flight, RC brake) |

Technical detail for developers: [`companion/README.md`](companion/README.md) (bridge,
wiring) and [`companion/cv_node/README.md`](companion/cv_node/README.md) (camera, detection,
RC brake FC parameters, barcode reader).

## Hardware

| Part | Component |
|---|---|
| Flight controller | CUAV V7 Nano (PX4) |
| Onboard computer | Raspberry Pi Zero 2W (own 5V/3A power supply), connected to the FC by USB (bench) or TELEM2 (flying) |
| Camera | Raspberry Pi Camera Module 3, facing forward |
| Indoor positioning | Micoair MTF-01 (optical flow + distance to the floor) |
| Range sensor | TFmini-S (damaged, not used) |
| GPS / compass | Matek SAM-M10Q (M10Q-5883) |
| Motors / ESCs | T-MOTOR F60 PRO V 1950KV, T-MOTOR F45A 6S |
| Propellers | HQProp Ethix S5 5040, inside prop guards |
| Radio | ELRS receiver + handheld transmitter |
| Telemetry | CUAV PW-LINK (WiFi to QGroundControl / the SHM Remote app) |

## Safety rules

1. **Props off** for every bench test.
2. **The software never arms the drone or changes its flight mode.** The pilot does, on
   the RC transmitter.
3. **The brake only works in Position mode.** Altitude and Stabilized turn it off: keep one on a switch, it's the pilot's way out.

## Checks

Every push to GitHub runs all the tests automatically (199 tests, no drone needed). To run
them on a computer: `pytest companion/j10_shm_protocol/tests companion/tests companion/cv_node/tests`.

**The RC brake against real PX4 (simulator, no drone):** `tools/px4_sitl_brake_test.py`
runs the bridge against PX4 SITL, fakes the camera, pushes the stick and checks that PX4
stops the drone: path clear → moves, obstacle → blocked, backward still works, camera
data stale → blocked, and the `JN10 brake` messages reach the ground station. How to
start the simulator is at the top of the script.
