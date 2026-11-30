# Testing JN-10, step by step

Do the steps **in order**. Each one needs the one before it to pass.
After each step, send the team a photo of the screen and ✅ or ❌.

> ⚠️ **Props OFF for steps 1 to 7.** Always.

| Step | What it checks | Result |
|---|---|---|
| 0 | Install the code on the Pi | ☐ |
| 1 | The Pi is connected to the flight controller (FC) | ☐ |
| 2 | The bridge talks to the FC | ☐ |
| 3 | The camera works, and the safety stop works | ☐ |
| 4 | Human detection: does it see people, how fast | ☐ |
| 5 | RC brake: the FC gets told what's ahead | ☐ |
| 6 | Barcode reader | ☐ |
| 7 | Live video on the SHM dashboard | ☐ |
| 8 | First flights | ☐ |

---

## Step 0. Install the code on the Pi

Once, on a fresh Pi: check it's 64-bit, and download the code.

```bash
uname -m          # must say: aarch64
git clone https://github.com/NathalieAlomari-ai/J10.git
```

Then, **every time** there's new code:

```bash
cd ~/J10
./test1.sh
```

✅ **Pass:** it ends with `all tests passed` and `Ready`.
The Pi needs internet for this (it downloads the human detection model).

❌ **If it fails:** send a photo of the last 20 lines.

---

## Step 1. Connect the Pi to the flight controller

USB cable, from the Pi to the FC:

- **Pi side:** the micro-USB port in the **middle**, marked **USB**. Not the one at the
  edge marked PWR: that one is power only.
- **FC side:** the FC's USB port (the one you'd use for QGroundControl on a laptop).
- Some micro-USB cables only charge. If nothing shows up, try another cable.

The Pi still gets its power from its own 5V supply (BEC), as before.

```bash
ls /dev/ttyACM*
```

✅ **Pass:** it shows `/dev/ttyACM0`.

❌ **If it says "No such file":** try another cable, or the other end of an OTG adapter.

---

## Step 2. The bridge

The bridge is the program that talks to the FC. Open a terminal window:

```bash
cd ~/J10
./run.sh bridge
```

✅ **Pass:** within a few seconds you see `FC HEARTBEAT received`.

Then `failsafe hover engaged: no CV command (node down?)`. **That's normal**: the camera
program isn't running yet. Leave this window open.

❌ **If it waits forever:** the Pi can't hear the FC. Check step 1, then restart the FC.

---

## Step 3. The camera, and the safety stop

**3a. The camera by itself.** In a second terminal window:

```bash
rpicam-still --rotation 180 -o ~/test.jpg
```

✅ **Pass:** it saves `~/test.jpg`, and the photo looks right (not black, not upside down).

The camera sits **upside down** on JN-10, so `--rotation 180` is what turns it the right
way up; the camera programs do the same by themselves (`J10_CV_CAMERA_ROTATION_DEG`,
default 180). If the photo is upside down *with* `--rotation 180`, the camera has been
remounted: run everything with `export J10_CV_CAMERA_ROTATION_DEG=0`.

Only one program can use the camera at a time. If it says the camera is busy, close the
video in the SHM Remote app (its camera server only holds the camera while someone
watches), or on the Pi: `pkill -f jn10_cam.py`.

**3b. The camera program.** In the same second window:

```bash
cd ~/J10
./run.sh camera
```

✅ **Pass:** the **bridge** window (the first one) shows `failsafe cleared`. The camera's
decisions are now reaching the FC.

**3c. The safety stop. The most important test.**

1. In the camera window, press **Ctrl-C** (stops the camera program).
   The bridge window must show `failsafe hover engaged: CV command marked invalid`.
2. Start the camera again (`./run.sh camera`). The bridge must show `failsafe cleared`.
3. Now pretend the camera program **crashed**. In a third terminal window:
   ```bash
   pkill -9 -f j10-cv-node
   ```
   The bridge window must show `failsafe hover engaged: CV command stale` straight away.
4. Start the camera again. `failsafe cleared` again.

✅ **Pass:** all four happen.

❌ **If 1 or 3 doesn't happen: STOP. Do not fly.** Send the team a photo.

---

## Step 4. Human detection

Stop the camera program first (Ctrl-C), then:

```bash
./run.sh detect
```

Stand in front of the camera, 2 to 3 m away. It checks 30 photos, then stops.

✅ **Pass:** lines like `frame 12:  420 ms  person 0.81`, and at the end a line like
`30 frames, 25 with a detection, median 420 ms`.

**Send the team that last line**: it tells us how fast detection is on the Pi.
Photos of what it saw are in `~/detect`.

❌ **If it says "human detection isn't installed":** connect the Pi to the internet and
run `./test1.sh` again.

---

## Step 5. RC brake (props off)

This is what makes the drone brake when the pilot flies toward a person or a wall.

JN-10 runs **PX4**: the brake is PX4's **Collision Prevention**, and it works in
**Position** mode.

**5a. Set up the FC once.** QGroundControl → Vehicle Setup → Parameters (search by name):

| Parameter | Set to |
|---|---|
| `CP_DIST` | `1.6` |
| `CP_GO_NO_DATA` | `1` |
| `CP_GUIDE_ANG` | `0` |

Then **reboot the FC** (Parameters → Tools → Reboot Vehicle).
Also check the indoor-flight settings in [`docs/fc_setup.md`](docs/fc_setup.md) (section 1).

When the bridge starts it checks these and prints `PX4 setup OK` or `PX4 setup: …` with
what's wrong.

**5b. Test it.** Connect QGroundControl over the PW-LINK, as usual (or the SHM Remote
app: its message list shows the same). Run `./run.sh bridge` in one window and
`./run.sh camera` in another. In QGroundControl, watch the **messages** (the bell /
megaphone icon at the top):

| Do this | Messages must show |
|---|---|
| Nothing in front of the camera | `JN10: path clear` |
| Cover the camera with your hand | `JN10 brake: can't see (blank view)` |
| Uncover it | `JN10: path clear` |
| Someone stands 3 m in front | `JN10 brake: person ahead` |
| Ctrl-C the camera program | `JN10 brake: camera data stale` |

✅ **Pass:** all five.

❌ **If the last one doesn't happen: do not fly.** A broken camera would look like a
clear path.

---

## Step 6. Barcode reader

```bash
./run.sh scan
```

Hold a product with a barcode about 30 cm in front of the camera.

✅ **Pass:** a line appears for the product, like
`NO DATE   05901234123457  no expiry date  [EAN13]`.
Press Ctrl-C to stop. Photos are in `~/scans`.

**With expiry dates:** make a list in Excel with three columns: `code`, `name`,
`expiry` (date as `2027-03-01`). Save it as CSV, copy it to the Pi as
`~/products.csv`, and run `./run.sh scan` again. Now the lines say `EXPIRED`,
`EXPIRING` or `OK`.

---

## Step 7. Live video on the SHM dashboard

The drone's camera on the SHM screen, through the same media server the DJI drones use.
The Pi needs WiFi that reaches the UAT server.

**7a. Tell the Pi where the server is (once).** Ask Shafiq for three things: the server's
**domain**, and the stream **username and password** (`MEDIAMTX_PUBLISH_USER` /
`MEDIAMTX_PUBLISH_PASS` in the server's `.env`). **Never send the password in a chat**:
type it straight into the Pi.

```bash
nano ~/jn10-stream.env
```

Write these three lines (the real domain, username and password instead of the
examples), then Ctrl-O, Enter, Ctrl-X:

```
J10_CV_STREAM_URL=rtmp://uat.example.com:1935
J10_CV_STREAM_USER=the-username
J10_CV_STREAM_PASS=the-password
```

Then lock the file so only you can read it: `chmod 600 ~/jn10-stream.env`

**7b. The drone's stream name.** Every drone needs its own name on the server (the DJI
drones use their serial number). JN-10's comes from its Pi:

```bash
./run.sh stream --print-name      # e.g. jn10-3f9a2c41
```

**Send that name to Shafiq**: he adds it to the SHM dashboard. (To choose a name instead,
add `J10_CV_STREAM_NAME=...` to the file. It must not be any DJI drone's serial.)

**7c. Quick test.** Stop the camera program first (only one program can use the camera):

```bash
./run.sh stream
```

✅ **Pass:** it prints the address and keeps running with no errors, and the video plays
at the WebRTC address it prints (open it in a browser). Ctrl-C to stop.

❌ **If it stops with "ffmpeg stopped"**: check the domain and the login in
`~/jn10-stream.env`, then that the Pi reaches the server: `ping <the domain>`.

**7d. With the camera program.** Now just:

```bash
./run.sh camera
```

It prints `live video: ON`. The video goes to the server **while** the camera watches for
obstacles and people. Check the SHM screen shows it.

---

## Step 8. First flights

**Only when steps 1 to 7 all pass**, and the drone already holds its position well in
**Position** mode (no drifting).

Before the first run:

- **Move the Pi to TELEM2.** PX4 won't arm with the USB cable plugged in
  ([`docs/fc_setup.md`](docs/fc_setup.md) section 2).
- Put **Altitude** (or **Stabilized**) on a switch. They turn all braking off: it's the
  pilot's way out.

Fly in **Position** mode, slowly, toward each target, in this order:

| # | Fly toward | Pass |
|---|---|---|
| 1 | A cardboard box | Stops 1 m or more before it, 10 out of 10 times |
| 2 | A life-size printed photo of a person | The same |
| 3 | A real person, behind a table | The same |
| 4 | An empty corridor, for 5 minutes | Brakes for no reason at most once |

---

## If something goes wrong

| You see | It means |
|---|---|
| `run ./test1.sh first` | The code isn't installed. Do step 0 |
| `live video: OFF` | No `~/jn10-stream.env`, or it has no `J10_CV_STREAM_URL`. Step 7a |
| `live stream down: reconnecting` | The Pi lost the server (WiFi?). It keeps retrying on its own; flying isn't affected |
| `failed to initialize CV node (camera backend 'picamera2')` | The camera isn't found. Check the ribbon cable, then step 3a |
| Bridge stuck before `FC HEARTBEAT received` | The Pi can't hear the FC. Step 1 |
| `Preflight Fail: USB connected` | PX4 won't arm with the Pi on USB. Use TELEM2 for flying ([`docs/fc_setup.md`](docs/fc_setup.md) section 2) |
| `PX4 setup: CP_DIST…` in the bridge window | Collision Prevention is off or `CP_DIST` isn't 1.6. Step 5a |
| The drone won't move at all in Position mode | No obstacle data: the bridge isn't running (PX4 switches to Hold after 5 s). Start `./run.sh bridge`, or fly in Altitude |
| The drone won't go forward in Position mode | Read the messages: they say why (`JN10 brake: ...`). Fly backward, or switch to Altitude |

More detail, for later: [`docs/bench_test_guide.md`](docs/bench_test_guide.md).
