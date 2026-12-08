"""AppBroadcaster: the brake data, also to the pilot's phone app over the drone's WiFi.

The bridge sends what the camera sees ahead to PX4 as OBSTACLE_DISTANCE. On JN-10 the Pi
and the phone are both WiFi clients of the same PW-Link, and PX4 doesn't send a link's
messages back out on that same link, so the app never sees them. This sends a copy
straight to the phone: the same OBSTACLE_DISTANCE, a few times a second, and the same
"JN10 brake: ..." STATUSTEXT when the reason changes.

Why a broadcast, on its own port (default ``192.168.4.255:14551``):

- The Pi doesn't know the phone's address, and there may be more than one viewer.
- **Not on 14550.** The app replies to whoever last sent it a packet on its drone port,
  so a packet from the Pi there would turn the app's commands toward the Pi. On a separate
  port, the app only listens (see the app's companion listener) and never answers.

It has its own MAVLink encoder (system 1, component 191 like the bridge), so its sequence
numbers never mix with the stream PX4 counts link loss on. Anything that goes wrong here
is logged once and dropped: the copy to the phone must never cost the FC its brake data.
"""

from __future__ import annotations

import logging
import socket
import time
from typing import Optional

from pymavlink import mavutil

log = logging.getLogger("j10.mavlink_bridge.app")

APP_DRONE_PORT = 14550


def parse_target(target: str) -> tuple[str, int]:
    host, sep, port = target.rpartition(":")
    if not sep or not host or not port.isdigit() or not 0 < int(port) < 65536:
        raise ValueError(f"app_broadcast must be host:port, not {target!r}")
    if int(port) == APP_DRONE_PORT:
        # The app sends its commands to whoever last wrote to this port (see above).
        raise ValueError(f"app_broadcast must not use port {APP_DRONE_PORT}, the app's drone port")
    return host, int(port)


class AppBroadcaster:
    VIDEO_EVERY_S = 2.0
    # The last brake status goes out again this often: on a lossy link (the PW-Link drops
    # 10%+ with video) a status sent only on change can be lost, leaving the app showing
    # an old reason for as long as nothing changes.
    STATUS_EVERY_S = 2.0

    def __init__(self, target: str, rate_hz: float, source_system: int, source_component: int,
                 sock: Optional[socket.socket] = None, video_url: str = ""):
        self._addr = parse_target(target)
        self._video_url = video_url
        self._next_video = 0.0
        self._last_status: Optional[tuple[int, bytes]] = None
        self._next_status = 0.0
        self._period = 1.0 / rate_hz
        self._next = 0.0
        self._t0 = time.monotonic()
        self._sock = sock or socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self._mav = mavutil.mavlink.MAVLink(None, srcSystem=source_system, srcComponent=source_component)
        self._failed = False
        log.info("brake data also broadcast to the app at %s:%d", *self._addr)

    def obstacles(self, report, now: Optional[float] = None) -> None:
        """The same OBSTACLE_DISTANCE the FC gets, at most ``rate_hz`` times a second."""
        now = time.monotonic() if now is None else now
        if now < self._next:
            return
        self._next = now + self._period
        if self._video_url and now >= self._next_video:
            self._next_video = now + self.VIDEO_EVERY_S
            self.video()
        if self._last_status is not None and now >= self._next_status:
            self._next_status = now + self.STATUS_EVERY_S
            self._send(self._mav.statustext_encode(*self._last_status))
        self._send(self._mav.obstacle_distance_encode(
            max(0, int((now - self._t0) * 1e6)),  # since start; never negative (uint64)
            mavutil.mavlink.MAV_DISTANCE_SENSOR_UNKNOWN,
            list(report.distances_cm),
            max(1, min(255, int(round(report.increment_deg)))),
            report.min_distance_cm,
            report.max_distance_cm,
            report.increment_deg,
            report.angle_offset_deg,
            mavutil.mavlink.MAV_FRAME_BODY_FRD,
        ))

    def video(self) -> None:
        """Announce the live video address (MAVLink VIDEO_STREAM_INFORMATION), "{ip}"
        filled in with this computer's address towards the app. The app plays exactly
        this, rather than guessing from the sender address, which is wrong behind a
        relay (the Android emulator sees the laptop's)."""
        ip = self.local_ip()
        if ip is None and "{ip}" in self._video_url:
            return  # not on the app's network right now
        uri = self._video_url.replace("{ip}", ip or "")
        self._send(self._mav.video_stream_information_encode(
            1, 1, mavutil.mavlink.VIDEO_STREAM_TYPE_RTPUDP, mavutil.mavlink.VIDEO_STREAM_STATUS_FLAGS_RUNNING,
            0.0, 0, 0, 0, 0, 0, b"jn10", uri.encode()[:160]))

    def local_ip(self) -> Optional[str]:
        """This computer's address on the network the app is on (the one the broadcast
        leaves from). No packet is sent: connecting a UDP socket only picks a route."""
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                # Linux refuses to aim a socket at a broadcast address without this.
                s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
                s.connect(self._addr)
                ip = s.getsockname()[0]
            return None if ip.startswith("0.") else ip
        except OSError:
            return None

    def status(self, severity: int, text: bytes, now: Optional[float] = None) -> None:
        """Sent now, and repeated every STATUS_EVERY_S with the obstacle data until the
        next status replaces it."""
        now = time.monotonic() if now is None else now
        self._last_status = (severity, text[:50])
        self._next_status = now + self.STATUS_EVERY_S
        self._send(self._mav.statustext_encode(severity, text[:50]))

    def _send(self, msg) -> None:
        try:
            self._sock.sendto(msg.pack(self._mav), self._addr)
        except OSError as e:
            if not self._failed:  # e.g. not on the drone WiFi: say so once, not 5x a second
                log.warning("can't send brake data to the app (%s); still sending it to the FC", e)
                self._failed = True

    def close(self) -> None:
        self._sock.close()
