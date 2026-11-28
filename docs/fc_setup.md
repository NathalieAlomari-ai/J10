# Flight controller setup

ArduPilot parameters JN-10 needs on the CUAV V7 Nano. Set them in Mission Planner
(Config → Full Parameter List), write, then reboot the FC.

> ⚠️ Parameter numbers change between ArduPilot releases. Check each one against the
> ArduPilot wiki for your firmware version before the first flight.

## 1. Flying indoors without GPS (MTF-01)

The MTF-01 gives the flight controller its position indoors: optical flow for sideways
movement, its distance sensor for height. Loiter (and so the RC brake) only works once
this is right.

```
AHRS_EKF_TYPE   3      EK3_ENABLE      1      GPS_TYPE        0
EK3_SRC1_POSXY  0      EK3_SRC1_VELXY  5      # 5 = optical flow
EK3_SRC1_POSZ   2      EK3_SRC1_VELZ   0      # 2 = rangefinder
SERIALx_PROTOCOL 32    # x = the FC port the MTF-01 is wired to; 32 = MSP
FLOW_TYPE        6     # MSP
RNGFND1_TYPE     32    # MSP: the MTF-01's own distance sensor
RNGFND1_ORIENT   25    # pointing down
```

- **The TFmini-S is damaged.** Make sure it isn't the height source: `RNGFND1_TYPE` must
  be the MTF-01 (32), and no other `RNGFNDx_TYPE` should point at the TFmini.
- A wrong `FLOW_TYPE` doesn't show an error: the flow is just silently ignored.
- **Calibrate the optical flow on the real drone** (`FLOW_FXSCALER`, `FLOW_FYSCALER`,
  `FLOW_ORIENT_YAW`; ArduPilot wiki "Optical Flow Sensor Testing and Setup").
  Uncalibrated flow makes the drone drift slowly in Loiter, which looks like a software
  bug and isn't.

**Check:** hover in Loiter with the sticks centered. It should stay in place.

## 2. The Pi on USB

Nothing to set. The FC's USB port speaks MAVLink by default.

(Only if the Pi is wired to a UART port instead: `SERIALx_PROTOCOL 2` and
`SERIALx_BAUD 921` on that port.)

## 3. The RC brake

Lets the Pi's camera brake the drone while the pilot flies. Details:
[`companion/cv_node/README.md`](../companion/cv_node/README.md) "Braking under RC".

```
PRX1_TYPE        2     # proximity data from the Pi (MAVLink)
AVOID_ENABLE     3     # fence + proximity
AVOID_MARGIN     1.5   # stop 1.5 m short; must equal J10_CV_BRAKE_DISTANCE_M
AVOID_BEHAVE     1     # stop, don't slide along the obstacle
AVOID_BACKUP_SPD 0     # don't back away by itself
```

Fly in **Loiter**. **Stabilize** has no braking: keep it on a switch as the pilot's way out.
