# Flight controller setup (PX4)

PX4 parameters JN-10 needs on the CUAV V7 Nano. Set them in **QGroundControl**
(Vehicle Setup → Parameters, search by name), then **reboot the FC**
(Parameters → Tools → Reboot Vehicle).

> Checked against the PX4 source (v1.17). Names and values are stable across recent
> releases, but check each one exists in QGC before the first flight: a parameter QGC
> can't find means a different firmware version.

## 1. Flying indoors without GPS

PX4 holds its position indoors from the optical flow (sideways) and the downward
distance sensor (height). Position mode, and so the RC brake, only works once this is
right.

| Parameter | Set to | Why |
|---|---|---|
| `SYS_HAS_GPS` | `0` | No GPS on JN-10; otherwise the missing GPS fails the preflight checks |
| `EKF2_GPS_CTRL` | `0` | Don't wait for GPS |
| `COM_ARM_WO_GPS` | `1` | Allow arming without GPS |
| `EKF2_OF_CTRL` | `1` | Use optical flow |
| `EKF2_RNG_CTRL` | `1` | Use the distance sensor |
| `EKF2_HGT_REF` | `2` (range sensor) | Height from the downward distance sensor. `0` (barometer) if the floor isn't flat |

- JN-10 already had flow and the downward distance sensor working on 2026-11-28
  (`EKF2_OF_CTRL=1`, `EKF2_RNG_CTRL=1`, a downward `DISTANCE_SENSOR` reading 7 cm on the
  ground), but also `SYS_HAS_GPS=1` and `EKF2_HGT_REF=1` (GPS): fix those two.
- **The TFmini-S is damaged.** Make sure it isn't the height source: the distance sensor
  PX4 uses should be the MTF-01's.
- **Calibrate the optical flow on the real drone** (PX4 docs "Optical Flow",
  `SENS_FLOW_SCALE`, `SENS_FLOW_ROT`). Uncalibrated flow makes the drone drift slowly in
  Position mode, which looks like a software bug and isn't.

**Check:** hover in **Position** mode with the sticks centered. It should stay in place.

## 2. The Pi's link to the FC

**For bench tests: USB.** The Pi's USB port to the FC's USB port. Nothing to set: PX4
starts MAVLink on USB when the Pi talks to it (`SYS_USB_AUTO=2`, `USB_MAV_MODE=2`
onboard).

> ⚠️ **PX4 won't arm while USB is connected** ("Preflight Fail: USB connected"). That
> doesn't matter for steps 1–6 (props off, no arming), but it does for flying.

**For flying: TELEM2 (the PX4 way).** Pi UART (GPIO 14/15 → `/dev/serial0`) to the FC's
TELEM2 port (TX↔RX, GND↔GND, *not* the 5 V pin):

| Parameter | Set to |
|---|---|
| `MAV_1_CONFIG` | `102` (TELEM 2) |
| `MAV_1_MODE` | `2` (Onboard) |
| `SER_TEL2_BAUD` | `921600` |

`run.sh bridge` uses `/dev/serial0` whenever `/dev/ttyACM0` isn't there. On the Pi, free
the UART from the login console first: `sudo raspi-config` → Interface → Serial port →
login shell **No**, hardware **Yes**, reboot.

(Only if you must fly on USB: `CBRK_USB_CHK=197848` turns the USB check off. PX4 calls
flying on USB unsafe: the connector can work loose in flight.)

**System ID:** the bridge sends as system 1, the same as the FC (`MAV_SYS_ID=1`). Keep
them equal: PX4 only passes the bridge's "JN10 brake: …" messages on to the ground
station when they come from its own system ID.

## 3. The RC brake (Collision Prevention)

Lets the Pi's camera brake the drone while the pilot flies. PX4 calls it
**Collision Prevention**; it uses the `OBSTACLE_DISTANCE` messages the bridge sends.

| Parameter | Set to | Why |
|---|---|---|
| `CP_DIST` | `1.1` | Stop 1.1 m short. **Must be `brake_distance_m` + 0.1** (cv_node reports "can't see" at 1.0 m). `-1` = off |
| `CP_GO_NO_DATA` | `1` | The camera only sees ahead. With `0`, PX4 also refuses to fly sideways and backward (no data there) |
| `CP_GUIDE_ANG` | `0` | Stop at the obstacle, don't slide along it |
| `CP_DELAY` | `0.4` (default) | Camera + bridge delay. Raise it if the drone stops late |

Why 1.1 and not 1.0: PX4 lets the drone creep (~0.15 m/s at full stick) toward an
obstacle reported *exactly* at `CP_DIST`, and pushes it back from one well inside it.
"Can't see" is reported at a fixed 1.0 m that moves with the drone, so only `CP_DIST`
just above 1.0 makes a covered lens hold the drone still. Measured in PX4 SITL with
`tools/px4_sitl_brake_test.py`: obstacle at `CP_DIST` crept +0.5–0.7 m in 4 s, 0.05–0.1 m
inside it held, 0.3 m inside pushed the drone back ~0.9 m. Re-run at the 1 m setting
(CP_DIST 1.1, obstacle at 1.0 m, 2026-12-02): all 5 checks pass; full forward stick
with the obstacle ahead eased the drone back 0.5 m instead of moving it forward.

The bridge checks `CP_DIST`, `CP_GO_NO_DATA` and (on USB) `CBRK_USB_CHK` when it starts
and warns about anything wrong (`PX4 setup: …` in its window). It never changes them.

How it behaves:

- Works in **Position** mode only. **Altitude** and **Stabilized** have no braking: put
  one of them on a switch as the pilot's way out.
- Only the camera's arc ahead (~53°) is braked. Sideways, backward, up and down are
  never blocked.
- If the bridge stops sending (Pi crashed, cable out), PX4 stops all horizontal movement
  after 0.5 s ("No obstacle data, not moving"), and after 5 s switches to **Hold**.
  Switch to Altitude or Stabilized to fly out by hand.
