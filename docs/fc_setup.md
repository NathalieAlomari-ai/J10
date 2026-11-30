# Flight controller setup (PX4)

JN-10's flight controller (CUAV V7 Nano) runs **PX4**. These are the parameters the
drone's software needs. Set them in QGroundControl (Vehicle Setup → Parameters), save,
then reboot the FC.

> ⚠️ Parameter names change between PX4 releases. Check each one against the PX4 docs
> for your firmware version before the first flight. Names below are from PX4's current
> source.

## 1. Connecting the Pi

**Over USB (what we use now):** nothing to set to talk. The FC's USB port speaks MAVLink
on its own, and PX4 always passes messages from USB on to the other links, so the Pi's
messages reach QGroundControl.

**But PX4 won't arm with USB plugged in** ("Preflight Fail: Flying with USB is not
safe"). For flight tests with the Pi on USB:

```
CBRK_USB_CHK   197848   # allow arming with USB connected
```

PX4 recommends against this on a finished product. It's fine for testing (PX4's own
description says so). For the final drone, wire the Pi to TELEM2 instead:

```
MAV_1_CONFIG   102       # TELEM 2
MAV_1_MODE     2         # Onboard
SER_TEL2_BAUD  921600
```

and start the bridge with `J10_BRIDGE_SERIAL_PORT=/dev/serial0 ./run.sh bridge`.

## 2. Flying indoors without GPS (MTF-01)

The MTF-01 gives PX4 its position indoors: optical flow for sideways movement, its
distance sensor for height. **Position mode, and so the RC brake, only works once this
is right.** If the drone already holds still in Position mode, skip this section.

Wire and configure the MTF-01 itself per Micoair's PX4 instructions, then:

```
EKF2_OF_CTRL   1    # use optical flow (EKF2_OF0_CTRL on the newest firmware)
EKF2_RNG_CTRL  2    # use the distance sensor for height
EKF2_HGT_REF   2    # height reference: distance sensor (flat warehouse floor)
EKF2_GPS_CTRL  0    # no GPS indoors
```

- **The TFmini-S is damaged.** Make sure PX4 isn't reading it: `SENS_TFMINI_CFG` = 0
  (disabled), so the MTF-01 is the only distance sensor.
- Calibrate the optical flow on the real drone (PX4 docs: "Optical Flow"). Uncalibrated
  flow makes the drone drift slowly in Position mode, which looks like a software bug
  and isn't.

**Check:** hover in Position mode with the sticks centered. It should stay in place.

## 3. The RC brake (collision prevention)

The Pi sends what its camera sees ahead (MAVLink `OBSTACLE_DISTANCE`), and PX4's
collision prevention stops the drone short of it while the pilot flies. Details:
[`companion/cv_node/README.md`](../companion/cv_node/README.md) "Braking under RC".

```
CP_DIST        1.5   # stop 1.5 m short. Must equal J10_CV_BRAKE_DISTANCE_M (default 1.5)
CP_GO_NO_DATA  1     # IMPORTANT: allow moving where the camera can't see (sides, back)
CP_GUIDE_ANG   0     # don't steer the drone sideways around obstacles: the pilot steers
CP_DELAY       0.4   # default; raise it if the drone stops later than 1.5 m
```

- **`CP_GO_NO_DATA` must be 1.** The camera only sees ahead (about 53 degrees). With 0,
  PX4 refuses to move the drone anywhere the camera can't see: no sideways, no backing
  away.
- **Only in Position mode.** **Altitude** and **Stabilized** have no braking: they're the
  pilot's way out if the braking gets in the way (camera broken, a false brake that won't
  clear). Put one on a switch.
- If the Pi stops sending entirely (bridge not running), PX4 won't move the drone in
  Position mode, warns "No obstacle data, not moving", and after 5 s switches to Hold.
- With the sticks centered, nothing is braked or pushed: the brake only limits stick
  input toward an obstacle.

## 4. Offboard (only if the Pi flies the drone)

Not needed for RC flight. When the Pi's velocity commands should fly the drone (PX4
Offboard mode):

```
COM_OF_LOSS_T  1.0   # default: commands silent this long = "offboard lost"
COM_OBL_RC_ACT 5     # then: Hold (0 = Position mode, the default, also works)
```

The bridge streams commands 20 times a second, so this only triggers if it stops
completely.
