#!/usr/bin/env python3
"""End-to-end check of the RC brake against PX4 SITL (no drone, no Pi, no camera).

The real bridge (``j10-mavlink-bridge``) talks to a PX4 simulator; this script stands in
for the camera (writes obstacle scans into the bridge's shared memory) and for the pilot
(MANUAL_CONTROL sticks over a second MAVLink link). It then checks what PX4's Collision
Prevention does with the bridge's OBSTACLE_DISTANCE messages:

  1. path clear            → stick forward moves the drone forward
  2. obstacle at 1.5 m     → stick forward does NOT move it (CP_DIST=1.6, see fc_setup.md)
  3. obstacle ahead      → stick backward still works (CP_GO_NO_DATA=1)
  4. camera data stale   → the bridge reports "can't see" → forward blocked again

Needs a PX4 SITL with position (GPS on), e.g. PX4 SIH instance 9 (system ID 10):
    cd ~/PX4-Autopilot && PX4_SYS_AUTOSTART=10040 PX4_SIM_MODEL=sihsim_quadx \\
        ./build/px4_sitl_default/bin/px4 -i 9 -d
then, from the J10 repo with the venv active:
    python3 tools/px4_sitl_brake_test.py
It sets CP_DIST / CP_GO_NO_DATA / CP_GUIDE_ANG on the simulator and starts the bridge
itself (on the SITL offboard link, UDP 14549). Never run it against a real drone.
"""

from __future__ import annotations

import math
import os
import signal
import struct
import subprocess
import sys
import threading
import time

from pymavlink import mavutil

from j10_shm_protocol import NO_DATA_CM, OBSTACLE_BINS, REASON_BLOCKED, REASON_CLEAR, ObstacleScanWriter

SYS_ID = int(os.environ.get("SITL_SYS_ID", "10"))         # PX4 instance 9
PILOT_LINK = os.environ.get("SITL_PILOT_LINK", "udpin:0.0.0.0:14550")  # GCS link
BRIDGE_LINK = os.environ.get("SITL_BRIDGE_LINK", "udpin:0.0.0.0:14549")  # offboard link, i=9
OBS_SHM = "j10_sitl_obstacles"
CMD_SHM = "j10_sitl_cmd"
HFOV, BIN = 53.0, 4.0


class Pilot:
    """A ground station: heartbeats, sticks at 25 Hz, telemetry."""

    def __init__(self):
        self.m = mavutil.mavlink_connection(PILOT_LINK, source_system=255, source_component=190)
        self.sticks = (0, 0, 500, 0)  # x(pitch) y(roll) z(throttle 0..1000) r(yaw)
        self.pos = (0.0, 0.0, 0.0)
        self.armed = False
        self.mode = 0
        self.texts: list[str] = []
        self._stop = False
        threading.Thread(target=self._tx, daemon=True).start()
        threading.Thread(target=self._rx, daemon=True).start()

    def _tx(self):
        n = 0
        while not self._stop:
            if n % 25 == 0:
                self.m.mav.heartbeat_send(6, 8, 0, 0, 4)
            x, y, z, r = self.sticks
            self.m.mav.manual_control_send(SYS_ID, x, y, z, r, 0)
            n += 1
            time.sleep(0.04)

    def _rx(self):
        while not self._stop:
            msg = self.m.recv_match(blocking=True, timeout=0.5)
            if msg is None or msg.get_srcSystem() != SYS_ID:
                continue
            t = msg.get_type()
            if t == "LOCAL_POSITION_NED":
                self.pos = (msg.x, msg.y, msg.z)
            elif t == "HEARTBEAT" and msg.get_srcComponent() == 1:
                self.armed = bool(msg.base_mode & 128)
                self.mode = msg.custom_mode
            elif t == "STATUSTEXT":
                self.texts.append(msg.text)
                print(f"    PX4: {msg.text}")

    def cmd(self, command, *p, tries=5):
        for _ in range(tries):
            self.m.mav.command_long_send(SYS_ID, 1, command, 0, *(list(p) + [0] * (7 - len(p))))
            ack = self.m.recv_match(type="COMMAND_ACK", blocking=True, timeout=1.0)
            if ack and ack.command == command:
                return ack.result
        return None

    def set_param(self, name, value, is_int=True):
        v = struct.unpack("<f", struct.pack("<i", int(value)))[0] if is_int else float(value)
        ptype = mavutil.mavlink.MAV_PARAM_TYPE_INT32 if is_int else mavutil.mavlink.MAV_PARAM_TYPE_REAL32
        for _ in range(5):
            self.m.mav.param_set_send(SYS_ID, 1, name.encode(), v, ptype)
            time.sleep(0.3)

    def position_mode(self):
        return self.cmd(176, 1, 3, 0)  # DO_SET_MODE: custom, POSCTL

    def stop(self):
        self._stop = True


def scan(writer: ObstacleScanWriter, distance_m: float | None):
    """Write one camera scan: None = path clear, else an obstacle across the view."""
    bins = int(round(HFOV / BIN))
    offset = -HFOV / 2 + BIN / 2
    max_cm = 1000
    d = max_cm + 1 if distance_m is None else int(distance_m * 100)
    distances = [d] * bins + [NO_DATA_CM] * (OBSTACLE_BINS - bins)
    writer.write(offset, BIN, 20, max_cm, distances,
                 REASON_CLEAR if distance_m is None else REASON_BLOCKED)


def push(pilot: Pilot, pitch: int, seconds: float) -> float:
    """Hold the pitch stick (+ = forward), return forward distance moved (m, NED x is
    north; SIH starts facing north)."""
    x0 = pilot.pos[0]
    pilot.sticks = (pitch, 0, 500, 0)
    time.sleep(seconds)
    x1 = pilot.pos[0]
    pilot.sticks = (0, 0, 500, 0)
    time.sleep(2.0)
    print(f"    stick {pitch:+d}: {x1 - x0:+.2f} m while held, {pilot.pos[0] - x1:+.2f} m after release")
    # Judged on the movement while the stick is held: after release the simulated drone
    # drifts ~0.2 m on its own.
    return x1 - x0


def main() -> int:
    writer = ObstacleScanWriter(OBS_SHM)
    feeding = {"distance": None, "on": True}

    def feed():
        while feeding["on"] is not None:
            if feeding["on"]:
                scan(writer, feeding["distance"])
            time.sleep(0.1)

    threading.Thread(target=feed, daemon=True).start()

    pilot = Pilot()
    print("waiting for PX4 SITL…")
    t0 = time.time()
    while pilot.mode == 0 and time.time() - t0 < 20:
        time.sleep(0.2)
    if pilot.mode == 0:
        print("no heartbeat from SITL on", PILOT_LINK)
        return 1

    print("setting Collision Prevention parameters")
    pilot.set_param("CP_DIST", float(os.environ.get("SITL_CP_DIST", "1.6")), is_int=False)
    pilot.set_param("CP_GO_NO_DATA", 1)
    pilot.set_param("CP_GUIDE_ANG", 0, is_int=False)

    env = dict(os.environ, J10_BRIDGE_SERIAL_PORT=BRIDGE_LINK,
               J10_BRIDGE_MAVLINK_SOURCE_SYSTEM=str(SYS_ID),
               J10_BRIDGE_OBSTACLE_SHM_NAME=OBS_SHM, J10_BRIDGE_SHM_NAME=CMD_SHM)
    bridge = subprocess.Popen(["j10-mavlink-bridge"], env=env, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, text=True)
    bridge_log: list[str] = []
    threading.Thread(target=lambda: [bridge_log.append(l.rstrip()) for l in bridge.stdout],
                     daemon=True).start()

    results = []
    try:
        time.sleep(4)
        print("arming in Position mode")
        pilot.sticks = (0, 0, 0, 0)
        for _ in range(20):
            pilot.position_mode()
            if pilot.cmd(400, 1) == 0:
                break
            time.sleep(1)
        if not pilot.armed:
            time.sleep(1)
        print("  armed:", pilot.armed)
        pilot.sticks = (0, 0, 800, 0)  # climb
        while -pilot.pos[2] < 2.0 and time.time() - t0 < 120:
            time.sleep(0.2)
        pilot.sticks = (0, 0, 500, 0)
        time.sleep(3)
        print(f"  hovering at {-pilot.pos[2]:.1f} m")

        feeding["distance"] = None
        time.sleep(1)
        time.sleep(3)
        moved = push(pilot, 600, 4)
        results.append(("path clear: forward moves", moved > 1.0, moved))

        for dist in [float(d) for d in os.environ.get("SITL_OBSTACLE_M", "1.5").split(",")]:
            feeding["distance"] = dist
            time.sleep(5)  # let the previous push's coast die out
            moved = push(pilot, 600, 4)
            results.append((f"obstacle at {dist} m: forward blocked", moved < 0.3, moved))

        moved = push(pilot, -600, 3)
        results.append(("obstacle ahead: backward still works", moved < -0.5, moved))

        feeding["distance"] = None
        feeding["on"] = False  # camera stops writing: the bridge must report "can't see"
        time.sleep(5)
        moved = push(pilot, 600, 4)
        results.append(("camera data stale: forward blocked", moved < 0.3, moved))
        feeding["on"] = True

        pilot.cmd(176, 1, 4, 6)  # AUTO.LAND
        t1 = time.time()
        while pilot.armed and time.time() - t1 < 40:
            time.sleep(0.5)
    finally:
        feeding["on"] = None
        bridge.send_signal(signal.SIGINT)
        try:
            bridge.wait(5)
        except subprocess.TimeoutExpired:
            bridge.kill()
        pilot.stop()
        writer.close()
        try:
            writer.unlink()
        except FileNotFoundError:
            pass

    print("\nbridge said:")
    for line in bridge_log:
        if any(k in line for k in ("HEARTBEAT", "PX4 setup", "RC brake", "not PX4", "system ID")):
            print("   ", line[-110:])
    print("\nresults:")
    ok = True
    for name, passed, moved in results:
        ok &= passed
        print(f"  {'PASS' if passed else 'FAIL'}  {name}  (moved {moved:+.2f} m)")
    brake_texts = [t for t in pilot.texts if "JN10" in t]
    seen = bool(brake_texts)
    print(f"  {'PASS' if seen else 'FAIL'}  brake messages reach the ground station  {brake_texts[:4]}")
    ok &= seen
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
