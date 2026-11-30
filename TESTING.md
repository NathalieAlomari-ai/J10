# Testing JN-10, step by step

Do the steps **in order**. Each one needs the one before it to pass.
After each step, send the team a photo of the screen and ✅ or ❌.

> ⚠️ **Props OFF for steps 1 to 6.** Always.

| Step | What it checks | Result |
|---|---|---|
| 0 | Install the code on the Pi | ☐ |
| 1 | The Pi is connected to the flight controller (FC) | ☐ |
| 2 | The bridge talks to the FC | ☐ |
| 3 | The camera works, and the safety stop works | ☐ |
| 4 | Human detection: does it see people, how fast | ☐ |
| 5 | RC brake: the FC gets told what's ahead | ☐ |
| 6 | Barcode reader | ☐ |
| 7 | First flights | ☐ |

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
- **FC side:** the same USB port you use for QGroundControl on a laptop.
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
rpicam-still -o ~/test.jpg     # on older Raspberry Pi OS: libcamera-still -o ~/test.jpg
```

✅ **Pass:** it saves `~/test.jpg`, and the photo looks right (not black, not upside down).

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

**5a. Set up the FC once.** The FC runs PX4. QGroundControl → Vehicle Setup →
Parameters:

| Parameter | Set to | Why |
|---|---|---|
| `CP_DIST` | `1.5` | Stop 1.5 m before an obstacle |
| `CP_GO_NO_DATA` | `1` | **Important.** Lets the drone move sideways and back, where the camera can't see |
| `CP_GUIDE_ANG` | `0` | Don't steer around obstacles by itself: the pilot steers |
| `CBRK_USB_CHK` | `197848` | Lets the drone arm with the Pi's USB cable plugged in (only needed for step 7) |

Save, then **reboot the FC**.
Also check the indoor-flight settings in [`docs/fc_setup.md`](docs/fc_setup.md) (section 2).

**5b. Test it.** Connect QGroundControl over the PW-LINK, as usual. Run `./run.sh bridge`
in one window and `./run.sh camera` in another. In QGroundControl, watch the
**messages** (the bell / notification icon at the top):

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

## Step 7. First flights

**Only when steps 1 to 6 all pass**, and the drone already holds its position well in
**Position mode** (no drifting).

Before the first run: put **Altitude** or **Stabilized** mode on a switch. Those modes
have no braking: they're the pilot's way out.

Fly in **Position mode**, slowly, toward each target, in this order:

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
| `failed to initialize CV node (camera backend 'picamera2')` | The camera isn't found. Check the ribbon cable, then step 3a |
| Bridge stuck before `FC HEARTBEAT received` | The Pi can't hear the FC. Step 1 |
| `Preflight Fail: Flying with USB is not safe` | Set `CBRK_USB_CHK` to `197848` (step 5a) |
| `No obstacle data, not moving` | The bridge isn't running. Start `./run.sh bridge` |
| The drone won't go forward in Position mode | Read the messages: they say why (`JN10 brake: ...`). Fly backward, or switch to Altitude mode |
| The drone won't move sideways or back | `CP_GO_NO_DATA` isn't 1 (step 5a) |

More detail, for later: [`docs/bench_test_guide.md`](docs/bench_test_guide.md).
