"""The brake data's copy for the phone app: what goes out, how often, never on the app's
drone port, and never at the expense of the FC's copy."""

import socket
import time
from unittest.mock import MagicMock

import pytest
from j10_shm_protocol import REASON_PERSON
from pymavlink import mavutil

from mavlink_bridge.app_broadcast import AppBroadcaster, parse_target
from test_bridge_obstacles import make_bridge, scan


def receiver():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    s.settimeout(1.0)
    return s, f"127.0.0.1:{s.getsockname()[1]}"


def parse(datagram):
    return mavutil.mavlink.MAVLink(None).parse_buffer(datagram)


def test_target_must_be_host_port_and_never_the_apps_drone_port():
    assert parse_target("192.168.4.255:14551") == ("192.168.4.255", 14551)
    for bad in ("192.168.4.255", ":14551", "host:abc", "host:0", "host:70000"):
        with pytest.raises(ValueError):
            parse_target(bad)
    with pytest.raises(ValueError, match="14550"):
        parse_target("192.168.4.255:14550")


def test_obstacles_go_out_as_obstacle_distance_from_the_companion():
    rx, target = receiver()
    bridge = make_bridge(scan(distances=(1001,) * 5 + (90, 90) + (1001,) * 6, reason=REASON_PERSON))
    app = AppBroadcaster(target, 5.0, source_system=1, source_component=191)
    app.obstacles(bridge._compute_obstacles(), now=100.0)
    (msg,) = parse(rx.recv(4096))
    assert msg.get_type() == "OBSTACLE_DISTANCE"
    assert (msg.get_srcSystem(), msg.get_srcComponent()) == (1, 191)
    assert min(msg.distances) == 90
    assert msg.frame == mavutil.mavlink.MAV_FRAME_BODY_FRD


def test_rate_is_limited():
    rx, target = receiver()
    app = AppBroadcaster(target, 5.0, source_system=1, source_component=191)
    report = make_bridge(scan())._compute_obstacles()
    for now in (10.0, 10.05, 10.1, 10.15, 10.21, 10.3):  # 5 Hz: only 10.0 and 10.21 go out
        app.obstacles(report, now=now)
    rx.settimeout(0.2)
    got = 0
    try:
        while True:
            rx.recv(4096)
            got += 1
    except socket.timeout:
        pass
    assert got == 2


def test_status_text_goes_out():
    rx, target = receiver()
    app = AppBroadcaster(target, 5.0, source_system=1, source_component=191)
    app.status(mavutil.mavlink.MAV_SEVERITY_WARNING, b"JN10 brake: person ahead")
    (msg,) = parse(rx.recv(4096))
    assert msg.get_type() == "STATUSTEXT" and msg.text == "JN10 brake: person ahead"


def test_a_send_failure_is_swallowed_and_logged_once(caplog):
    sock = MagicMock()
    sock.sendto.side_effect = OSError("Network is unreachable")
    app = AppBroadcaster("192.168.4.255:14551", 1000.0, 1, 191, sock=sock)
    report = make_bridge(scan())._compute_obstacles()
    with caplog.at_level("WARNING", logger="j10.mavlink_bridge.app"):
        for i in range(5):
            app.obstacles(report, now=float(i))
    assert sum("can't send brake data" in r.getMessage() for r in caplog.records) == 1


def test_bridge_sends_the_app_its_copy_after_the_fcs():
    rx, target = receiver()
    bridge = make_bridge(scan(), app_broadcast=target)
    bridge._send_obstacles(bridge._compute_obstacles())
    assert bridge._master.mav.obstacle_distance_send.call_count == 1  # the FC's copy
    types = set()
    rx.settimeout(0.5)
    try:
        while True:
            types |= {m.get_type() for m in parse(rx.recv(4096))}
    except socket.timeout:
        pass
    assert types == {"OBSTACLE_DISTANCE", "STATUSTEXT"}  # data + "JN10: path clear"


def test_a_broken_app_copy_never_costs_the_fc_its_data():
    bridge = make_bridge(scan(), app_broadcast="127.0.0.1:9")
    bridge._app = MagicMock()
    bridge._app.obstacles.side_effect = RuntimeError("boom")
    bridge._send_obstacles(bridge._compute_obstacles())
    assert bridge._master.mav.obstacle_distance_send.call_count == 1
    assert bridge._master.mav.statustext_send.call_count == 1


def test_off_by_default():
    assert make_bridge(scan())._app is None


def test_the_video_address_is_announced_with_this_computers_address(monkeypatch):
    sent = []

    class Sock:
        def setsockopt(self, *a): pass
        def sendto(self, data, addr): sent.append(data)
        def close(self): pass

    app = AppBroadcaster("127.0.0.255:14551", 5.0, 1, 191, sock=Sock(), video_url="http://{ip}:8889/jn10/whep")
    monkeypatch.setattr(app, "local_ip", lambda: "192.168.4.3")
    app.obstacles(make_bridge(scan())._compute_obstacles(), now=10.0)
    mav = mavutil.mavlink.MAVLink(None)
    msgs = [m for d in sent for m in (mav.parse_buffer(d) or [])]
    video = [m for m in msgs if m.get_type() == "VIDEO_STREAM_INFORMATION"]
    assert video and video[0].uri == "http://192.168.4.3:8889/jn10/whep"
    assert video[0].get_srcComponent() == 191
    sent.clear()
    app.obstacles(make_bridge(scan())._compute_obstacles(), now=10.5)  # next scan: no repeat within 2 s
    assert not [m for d in sent for m in (mav.parse_buffer(d) or []) if m.get_type() == "VIDEO_STREAM_INFORMATION"]


def test_no_video_announced_without_an_address_or_a_url(monkeypatch):
    sent = []

    class Sock:
        def setsockopt(self, *a): pass
        def sendto(self, data, addr): sent.append(data)
        def close(self): pass

    app = AppBroadcaster("127.0.0.255:14551", 5.0, 1, 191, sock=Sock(), video_url="http://{ip}:8889/x")
    monkeypatch.setattr(app, "local_ip", lambda: None)
    app.obstacles(make_bridge(scan())._compute_obstacles(), now=10.0)
    quiet = AppBroadcaster("127.0.0.255:14551", 5.0, 1, 191, sock=Sock())
    quiet.obstacles(make_bridge(scan())._compute_obstacles(), now=10.0)
    mav = mavutil.mavlink.MAVLink(None)
    assert not [m for d in sent for m in (mav.parse_buffer(d) or []) if m.get_type() == "VIDEO_STREAM_INFORMATION"]


def test_the_brake_status_is_repeated_so_a_lost_one_heals():
    sent = []

    class Sock:
        def setsockopt(self, *a): pass
        def sendto(self, data, addr): sent.append(data)
        def close(self): pass

    app = AppBroadcaster("127.0.0.255:14551", 5.0, 1, 191, sock=Sock())
    report = make_bridge(scan())._compute_obstacles()
    app.status(4, b"JN10 brake: person ahead", now=10.0)
    mav = mavutil.mavlink.MAVLink(None)

    def texts(now):
        sent.clear()
        app.obstacles(report, now=now)
        return [m.text for d in sent for m in (mav.parse_buffer(d) or []) if m.get_type() == "STATUSTEXT"]

    assert texts(10.5) == [], "not again within 2 s"
    assert texts(12.1) == ["JN10 brake: person ahead"], "repeated with the obstacle data"
    app.status(6, b"JN10: path clear", now=12.2)
    assert texts(14.3) == ["JN10: path clear"], "the newest status is the one repeated"
