"""The MAVLink bridge: Pi <-> JN-10's PX4 flight controller (CUAV V7 Nano), fed by the
shared-memory adapter.

Responsibilities, and nothing else (see module docstring in ``__init__.py``):

  1. Open and hold a pymavlink Serial connection to the flight controller, send a companion
     -computer HEARTBEAT, and track the FC's own HEARTBEAT to know the link is alive.
  2. On every setpoint tick, read the latest CV command from shared memory.
  3. Translate it into a ``SET_POSITION_TARGET_LOCAL_NED`` velocity+yaw-rate message and
     send it at a fixed rate.
  4. If the CV command is missing, stale, or marked invalid — or the FC link itself has
     gone quiet — send zero velocity (hover) instead. This is the failsafe path and it is
     the default: everything else has to actively earn a non-zero setpoint.
  5. Braking under RC: forward the CV node's obstacle scan as ``OBSTACLE_DISTANCE``, which
     PX4's Collision Prevention acts on in Position mode (``CP_DIST`` > 0). A missing or
     stale scan is sent as "obstacle right ahead" (can't see means don't advance), and
     every change in what's braking the drone goes to the ground station as a
     ``STATUSTEXT`` (PX4 republishes it to every GCS link because it comes from the
     same system ID).
  6. On connect, read the PX4 parameters this setup depends on and log anything that
     would silently break it (see ``_check_px4_params``).

References for every MAVLink message/enum/bitmask used below are in ``README.md``.
"""

from __future__ import annotations

import logging
import os
import struct
import threading
import time
from dataclasses import dataclass
from typing import Optional

from j10_shm_protocol import NO_DATA_CM, OBSTACLE_BINS, REASON_TEXT, CVCommandReader, ObstacleScanReader
from pymavlink import mavutil

from .app_broadcast import AppBroadcaster
from .config import BridgeConfig

# MAVLink 2 from the start. pymavlink begins in MAVLink 1 and only switches once it hears
# a v2 packet, but JN-10's PX4 has MAV_PROTO_VER=1 and never sends one, so the bridge
# would stay on v1 forever, and OBSTACLE_DISTANCE (id 330) doesn't exist in v1: every
# obstacle report failed on the real drone (SITL speaks v2, which hid it). PX4 reads v2
# whatever MAV_PROTO_VER says. This must run before any connection is opened.
if not mavutil.mavlink20():
    os.environ["MAVLINK20"] = "1"
    mavutil.set_dialect(mavutil.current_dialect)

# PX4 settings the RC brake depends on: (param, check, what goes wrong otherwise).
# CBRK_USB_CHK is only checked when the bridge is on the FC's USB port.
CBRK_USB_CHK_KEY = 197848

log = logging.getLogger("j10.mavlink_bridge")

# POSITION_TARGET_TYPEMASK bits (MAVLink common.xml POSITION_TARGET_TYPEMASK enum), each a
# single "ignore this field" flag in this fixed order (bit -> field):
#   1 X_IGNORE, 2 Y_IGNORE, 4 Z_IGNORE, 8 VX_IGNORE, 16 VY_IGNORE, 32 VZ_IGNORE,
#   64 AX_IGNORE, 128 AY_IGNORE, 256 AZ_IGNORE, 512 FORCE_SET, 1024 YAW_IGNORE,
#   2048 YAW_RATE_IGNORE
# We want velocity + yaw rate control: ignore position, acceleration, and absolute yaw;
# use vx/vy/vz and yaw_rate. That's every "ignore" bit EXCEPT VX/VY/VZ_IGNORE and
# YAW_RATE_IGNORE:
#   X|Y|Z|AX|AY|AZ|YAW = 1+2+4+64+128+256+1024 = 1479 = 0x5C7 = 0b0000010111000111
# PX4 only acts on these setpoints in OFFBOARD mode (and only after they've been streaming
# for a moment); in Position/Altitude/Stabilized they are ignored. PX4's mavlink receiver
# accepts MAV_FRAME_BODY_NED with this mask (velocity + yaw rate).
_POSITION_TARGET_TYPEMASK_VELOCITY_AND_YAW_RATE = 0b0000_0101_1100_0111  # 1479 / 0x5C7


def _clamp(value: float, limit: float) -> float:
    if limit <= 0:
        return 0.0
    return max(-limit, min(limit, value))


@dataclass(frozen=True)
class ObstacleReport:
    """One OBSTACLE_DISTANCE message's worth, plus why."""

    angle_offset_deg: float
    increment_deg: float
    min_distance_cm: int
    max_distance_cm: int
    distances_cm: tuple  # OBSTACLE_BINS values
    status: str  # what's braking the drone, or "path clear"
    braking: bool
    failsafe: bool


@dataclass(frozen=True)
class Setpoint:
    vx: float
    vy: float
    vz: float
    yaw_rate: float
    failsafe: bool
    reason: str = ""


class MavlinkBridge:
    def __init__(self, config: BridgeConfig, cv_reader: Optional[CVCommandReader] = None,
                 obstacle_reader: Optional[ObstacleScanReader] = None):
        self.config = config
        self.cv_reader = cv_reader or CVCommandReader(
            name=config.shm_name, max_retries=config.shm_read_retries
        )
        self.obstacle_reader = (
            (obstacle_reader or ObstacleScanReader(name=config.obstacle_shm_name,
                                                   max_retries=config.shm_read_retries))
            if config.rc_brake_enabled else None
        )
        # The camera's arc, as the last scan described it: what "can't see" covers.
        self._obstacle_geometry: Optional[tuple] = None
        self._last_obstacle_status: Optional[str] = None
        self._master: Optional[mavutil.mavfile] = None
        self._t0 = time.monotonic()
        self._last_fc_heartbeat_mono = 0.0
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._link_lock = threading.Lock()
        self._autopilot: Optional[int] = None
        self._params_checked = False
        self._offboard_requested = False
        # The brake data, also to the phone app (off unless app_broadcast is set). Only
        # with the RC brake on: without it there's nothing to copy.
        self._app = (
            AppBroadcaster(config.app_broadcast, config.app_broadcast_rate_hz,
                           config.mavlink_source_system, config.mavlink_source_component,
                           video_url=config.app_video_url)
            if config.app_broadcast and self.obstacle_reader is not None else None
        )

    # -- connection lifecycle -----------------------------------------------------------

    def connect(self, heartbeat_timeout_s: float = 30.0) -> None:
        """Open the serial link and block until the FC's own HEARTBEAT is seen (this is
        also how pymavlink learns ``target_system``/``target_component`` — see README)."""
        log.info(
            "opening serial link to FC on %s @ %d baud",
            self.config.serial_port, self.config.baud,
        )
        self._master = mavutil.mavlink_connection(
            self.config.serial_port,
            baud=self.config.baud,
            source_system=self.config.mavlink_source_system,
            source_component=self.config.mavlink_source_component,
        )
        msg = self._wait_autopilot_heartbeat(heartbeat_timeout_s)
        if msg is None:
            raise TimeoutError(
                f"no HEARTBEAT from flight controller within {heartbeat_timeout_s}s "
                f"on {self.config.serial_port} — check wiring/baud (see README)"
            )
        # pymavlink's own target tracking can latch onto whichever heartbeat came first;
        # pin it to the autopilot.
        self._master.target_system = msg.get_srcSystem()
        self._master.target_component = msg.get_srcComponent()
        self._last_fc_heartbeat_mono = time.monotonic()
        log.info(
            "FC HEARTBEAT received: system=%d component=%d type=%d autopilot=%d",
            self._master.target_system, self._master.target_component,
            msg.type, msg.autopilot,
        )
        self._autopilot = msg.autopilot
        if msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_PX4:
            log.warning("flight controller is not PX4 (autopilot=%d): this branch is set up "
                        "for PX4 (docs/fc_setup.md)", msg.autopilot)
        if self._master.target_system != self.config.mavlink_source_system:
            log.warning("bridge system ID %d != FC system ID %d: PX4 won't pass the brake "
                        "messages on to the ground station. Set J10_BRIDGE_MAVLINK_SOURCE_SYSTEM=%d",
                        self.config.mavlink_source_system, self._master.target_system,
                        self._master.target_system)
        if not self._params_checked and msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4:
            # First connect only: on a reconnect the rx thread is running and would eat
            # the PARAM_VALUE replies.
            self._params_checked = True
            self._check_px4_params()

    def _wait_autopilot_heartbeat(self, timeout_s: float):
        """The FC's own HEARTBEAT. PX4 forwards other systems' heartbeats (the ground
        station's, over PW-LINK) to the companion link, and taking one of those as the FC
        would point every command and the link watchdog at the wrong system."""
        assert self._master is not None
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            msg = self._master.recv_match(type="HEARTBEAT", blocking=True,
                                          timeout=max(0.05, end - time.monotonic()))
            if msg is None:
                continue
            if (msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID
                    and msg.type not in (mavutil.mavlink.MAV_TYPE_GCS,
                                         mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER)):
                return msg
        return None

    # -- PX4 setup check ----------------------------------------------------------------------

    def _read_param(self, name: str, timeout_s: float = 1.5) -> Optional[float]:
        """One PARAM_REQUEST_READ, before the rx thread starts. PX4 sends integer params
        byte-for-byte in the float field (MAV_PARAM_TYPE_INT32), so decode those."""
        assert self._master is not None
        for _ in range(2):
            self._master.mav.param_request_read_send(
                self._master.target_system, self._master.target_component, name.encode(), -1)
            end = time.monotonic() + timeout_s
            while time.monotonic() < end:
                msg = self._master.recv_match(type="PARAM_VALUE", blocking=True,
                                              timeout=max(0.05, end - time.monotonic()))
                if msg is None:
                    break
                pid = msg.param_id if isinstance(msg.param_id, str) else msg.param_id.decode()
                if pid.rstrip("\x00") != name:
                    continue
                if msg.param_type == mavutil.mavlink.MAV_PARAM_TYPE_INT32:
                    return float(struct.unpack("<i", struct.pack("<f", msg.param_value))[0])
                return float(msg.param_value)
        return None

    def _check_px4_params(self) -> list[str]:
        """Log the PX4 settings that would make the RC brake silently do nothing. Returns
        the problems found (also used by the tests). Never changes anything on the FC."""
        problems: list[str] = []
        cp_dist = self._read_param("CP_DIST")
        if cp_dist is None:
            log.warning("couldn't read CP_DIST from the FC: check docs/fc_setup.md by hand")
            return problems
        hold_at = self.config.obstacle_failsafe_distance_m
        if cp_dist <= 0:
            problems.append(f"CP_DIST={cp_dist:g}: Collision Prevention is OFF, the RC brake "
                            f"does nothing. Set CP_DIST={hold_at + 0.1:g} (docs/fc_setup.md)")
        elif not hold_at < cp_dist <= hold_at + 0.2:
            # PX4 lets the drone creep toward an obstacle reported exactly at CP_DIST, and
            # pushes it back from one well inside. "Can't see" is reported at hold_at, so
            # CP_DIST just above it is what makes "can't see" hold the drone in place.
            problems.append(f"CP_DIST={cp_dist:g}: \"can't see\" is reported at {hold_at:g} m, "
                            f"so set CP_DIST={hold_at + 0.1:g} (a little more) or a covered "
                            f"camera won't hold the drone")
        go_no_data = self._read_param("CP_GO_NO_DATA")
        if go_no_data is not None and go_no_data < 1:
            problems.append("CP_GO_NO_DATA=0: the camera only sees ahead, so PX4 will also "
                            "refuse to fly sideways/backward. Set CP_GO_NO_DATA=1")
        if "ttyACM" in self.config.serial_port:
            usb = self._read_param("CBRK_USB_CHK")
            if usb is not None and int(usb) != CBRK_USB_CHK_KEY:
                problems.append("on the FC's USB port: PX4 refuses to arm while USB is "
                                "connected. Bench tests are fine; to fly, use TELEM2 "
                                "(docs/fc_setup.md) or set CBRK_USB_CHK=197848")
        for p in problems:
            log.warning("PX4 setup: %s", p)
        if not problems:
            log.info("PX4 setup OK: CP_DIST=%g (Collision Prevention on)", cp_dist)
        return problems

    def _maybe_request_offboard(self) -> None:
        # Off by default (see config.auto_request_offboard_mode): mode changes are left to
        # the human on the transmitter unless explicitly opted in. PX4 only accepts
        # OFFBOARD once setpoints are already streaming, so this runs from the loop.
        if self._offboard_requested or self._master is None:
            return
        self._offboard_requested = True
        log.warning("auto_request_offboard_mode=True — requesting OFFBOARD mode")
        try:
            self._master.set_mode("OFFBOARD")
        except Exception:  # noqa: BLE001
            log.exception("OFFBOARD request failed")

    # -- run loop -------------------------------------------------------------------------

    def run(self) -> None:
        """Blocks, running the heartbeat, receive, and setpoint-streaming loops until
        ``stop()`` is called (e.g. from a SIGINT/SIGTERM handler in ``__main__``)."""
        assert self._master is not None, "call connect() first"
        self._stop.clear()
        self._threads = [
            threading.Thread(target=self._heartbeat_loop, name="hb-tx", daemon=True),
            threading.Thread(target=self._rx_loop, name="rx", daemon=True),
        ]
        for t in self._threads:
            t.start()
        try:
            self._setpoint_loop()
        finally:
            self._shutdown_settle()

    def stop(self) -> None:
        self._stop.set()

    def _shutdown_settle(self) -> None:
        """Best-effort: send a short burst of zero-velocity setpoints before exiting, so a
        service restart (or a crash we're recovering from) doesn't leave the FC's last
        setpoint as the last thing it heard before the stream goes silent for 3s."""
        if self._master is None:
            return
        log.info("sending hover setpoints before shutdown")
        for _ in range(5):
            try:
                self._send_setpoint(Setpoint(0.0, 0.0, 0.0, 0.0, failsafe=True, reason="shutdown"))
            except Exception:  # noqa: BLE001 — best-effort, we're already exiting
                break
            time.sleep(0.05)

    # -- heartbeat / rx -------------------------------------------------------------------

    def _heartbeat_loop(self) -> None:
        assert self._master is not None
        period = self.config.heartbeat_period_s
        while not self._stop.is_set():
            try:
                self._master.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0, 0,
                    mavutil.mavlink.MAV_STATE_ACTIVE,
                )
            except Exception:
                log.exception("failed to send companion heartbeat")
            self._stop.wait(period)

    def _rx_loop(self) -> None:
        assert self._master is not None
        while not self._stop.is_set():
            try:
                msg = self._master.recv_match(blocking=True, timeout=0.5)
            except Exception:
                log.exception("serial read error")
                self._stop.wait(0.5)
                continue
            if msg is None:
                continue
            mtype = msg.get_type()
            if mtype == "HEARTBEAT" and msg.get_srcSystem() == self._master.target_system:
                with self._link_lock:
                    self._last_fc_heartbeat_mono = time.monotonic()
            elif mtype == "STATUSTEXT":
                log.info("FC STATUSTEXT: %s", msg.text)
            elif mtype == "BAD_DATA":
                log.debug("bad MAVLink data on link (parity/baud mismatch?): %r", msg)

    def fc_link_alive(self) -> bool:
        with self._link_lock:
            last = self._last_fc_heartbeat_mono
        return (time.monotonic() - last) < self.config.fc_link_timeout_s

    # -- setpoint computation / streaming --------------------------------------------------

    def _compute_setpoint(self) -> Setpoint:
        cfg = self.config
        cmd = self.cv_reader.read()

        if cmd is None:
            return Setpoint(0.0, 0.0, 0.0, 0.0, failsafe=True, reason="no CV command (node down?)")
        if not cmd.valid:
            return Setpoint(0.0, 0.0, 0.0, 0.0, failsafe=True, reason="CV command marked invalid")
        age = cmd.age_s()
        if age > cfg.cv_stale_timeout_s:
            return Setpoint(
                0.0, 0.0, 0.0, 0.0, failsafe=True,
                reason=f"CV command stale ({age * 1000:.0f} ms > {cfg.cv_stale_timeout_s * 1000:.0f} ms)",
            )
        if not self.fc_link_alive():
            return Setpoint(0.0, 0.0, 0.0, 0.0, failsafe=True, reason="FC link timeout")

        return Setpoint(
            vx=_clamp(cmd.vx, cfg.max_horizontal_speed_mps),
            vy=_clamp(cmd.vy, cfg.max_horizontal_speed_mps),
            vz=_clamp(cmd.vz, cfg.max_vertical_speed_mps),
            yaw_rate=_clamp(cmd.yaw_rate, cfg.max_yaw_rate_rps),
            failsafe=False,
        )

    def _send_setpoint(self, sp: Setpoint) -> None:
        assert self._master is not None
        time_boot_ms = int((time.monotonic() - self._t0) * 1000) & 0xFFFFFFFF
        self._master.mav.set_position_target_local_ned_send(
            time_boot_ms,
            self._master.target_system,
            self._master.target_component,
            self.config.coordinate_frame,
            _POSITION_TARGET_TYPEMASK_VELOCITY_AND_YAW_RATE,
            0.0, 0.0, 0.0,          # x, y, z — ignored by type_mask
            sp.vx, sp.vy, sp.vz,
            0.0, 0.0, 0.0,          # afx, afy, afz — ignored by type_mask
            0.0,                    # yaw — ignored by type_mask
            sp.yaw_rate,
        )

    # -- obstacle forwarding (braking under RC) ---------------------------------------------

    def _failsafe_geometry(self) -> tuple:
        if self._obstacle_geometry is not None:
            return self._obstacle_geometry
        cfg = self.config
        bins = max(1, min(OBSTACLE_BINS, round(cfg.obstacle_failsafe_hfov_deg / cfg.obstacle_failsafe_bin_deg)))
        increment = cfg.obstacle_failsafe_hfov_deg / bins
        return (-cfg.obstacle_failsafe_hfov_deg / 2.0 + increment / 2.0, increment, bins, 20, 1000)

    def _compute_obstacles(self) -> ObstacleReport:
        assert self.obstacle_reader is not None
        scan = self.obstacle_reader.read()
        if scan is not None:
            covered = sum(1 for d in scan.distances_cm if d != NO_DATA_CM)
            self._obstacle_geometry = (scan.angle_offset_deg, scan.increment_deg, covered,
                                       scan.min_distance_cm, scan.max_distance_cm)
        if scan is None or scan.age_s() > self.config.obstacle_stale_timeout_s:
            offset, increment, bins, min_cm, max_cm = self._failsafe_geometry()
            brake_cm = max(int(round(self.config.obstacle_failsafe_distance_m * 100)), min_cm + 1)
            distances = (brake_cm,) * bins + (NO_DATA_CM,) * (OBSTACLE_BINS - bins)
            status = "no camera data" if scan is None else "camera data stale"
            return ObstacleReport(offset, increment, min_cm, max_cm, distances, status,
                                  braking=True, failsafe=True)
        braking = scan.reason != 0
        return ObstacleReport(scan.angle_offset_deg, scan.increment_deg, scan.min_distance_cm,
                              scan.max_distance_cm, scan.distances_cm,
                              REASON_TEXT.get(scan.reason, "obstacle ahead"), braking=braking, failsafe=False)

    def _send_obstacles(self, report: ObstacleReport) -> None:
        assert self._master is not None
        self._master.mav.obstacle_distance_send(
            int((time.monotonic() - self._t0) * 1e6),
            mavutil.mavlink.MAV_DISTANCE_SENSOR_UNKNOWN,
            list(report.distances_cm),
            max(1, min(255, int(round(report.increment_deg)))),  # uint8 fallback for old FCs
            report.min_distance_cm,
            report.max_distance_cm,
            report.increment_deg,  # increment_f: used when non-zero
            report.angle_offset_deg,
            mavutil.mavlink.MAV_FRAME_BODY_FRD,  # angles relative to the nose, + = right
        )
        self._to_app(lambda app: app.obstacles(report))
        if report.status != self._last_obstacle_status:
            # Once per change: on the pilot's ground station, "why won't it go forward?"
            # has an answer. The log gets it too.
            if report.braking:
                log.warning("RC brake: %s", report.status)
                severity = mavutil.mavlink.MAV_SEVERITY_WARNING
            else:
                log.info("RC brake released: %s", report.status)
                severity = mavutil.mavlink.MAV_SEVERITY_INFO
            text = f"JN10 brake: {report.status}" if report.braking else f"JN10: {report.status}"
            self._master.mav.statustext_send(severity, text.encode("ascii", "replace")[:50])
            self._to_app(lambda app: app.status(severity, text.encode("ascii", "replace")))
            self._last_obstacle_status = report.status

    def _to_app(self, send) -> None:
        """The copy for the phone app: after the FC's, and never at its expense."""
        if self._app is None:
            return
        try:
            send(self._app)
        except Exception:
            log.exception("brake data to the app failed; the FC still has it")

    def _setpoint_loop(self) -> None:
        period = self.config.setpoint_period_s
        last_failsafe_reason = None
        next_tick = time.monotonic()
        overrun_warned_at = 0.0
        stream_started = time.monotonic()
        while not self._stop.is_set():
            sp = self._compute_setpoint()
            try:
                self._send_setpoint(sp)
            except Exception:
                log.exception("failed to send setpoint — attempting reconnect")
                self._reconnect()
            if self.obstacle_reader is not None:
                try:
                    self._send_obstacles(self._compute_obstacles())
                except Exception:
                    # A broken link already reconnects above; this is anything else, and it
                    # mustn't cost the setpoint stream. PX4 drops obstacle data 0.5 s after
                    # the last message (RANGE_STREAM_TIMEOUT_US) and then won't move.
                    log.exception("failed to send obstacle report")

            if (self.config.auto_request_offboard_mode and not self._offboard_requested
                    and time.monotonic() - stream_started > 1.0):
                self._maybe_request_offboard()

            if sp.failsafe and sp.reason != last_failsafe_reason:
                log.warning("failsafe hover engaged: %s", sp.reason)
            elif not sp.failsafe and last_failsafe_reason is not None:
                log.info("failsafe cleared, resuming CV-commanded velocity")
            last_failsafe_reason = sp.reason if sp.failsafe else None

            next_tick += period
            sleep_for = next_tick - time.monotonic()
            if sleep_for > 0:
                self._stop.wait(sleep_for)
            else:
                # We're falling behind the setpoint rate — resync instead of spiraling, and
                # log it (rate-limited) since sustained overrun means the loop is too slow
                # for this Pi, which is exactly the kind of thing to catch on the bench.
                now = time.monotonic()
                if now - overrun_warned_at > 1.0:
                    log.warning("setpoint loop overrun by %.1f ms", -sleep_for * 1000)
                    overrun_warned_at = now
                next_tick = now

    def _reconnect(self) -> None:
        if self._master is not None:
            try:
                self._master.close()
            except Exception:
                pass
        backoff = 0.5
        while not self._stop.is_set():
            try:
                self.connect()
                log.info("reconnected to flight controller")
                return
            except Exception:
                log.error("reconnect failed, retrying in %.1fs", backoff)
                self._stop.wait(backoff)
                backoff = min(backoff * 2, 5.0)
