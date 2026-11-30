"""Braking under RC, bridge side: the CV node's obstacle scan goes to the FC as
OBSTACLE_DISTANCE, and a missing or stale scan goes as "can't see", never as "clear"."""

import time
from dataclasses import dataclass
from typing import Optional
from unittest.mock import MagicMock

import pytest
from j10_shm_protocol import NO_DATA_CM, OBSTACLE_BINS, REASON_CLEAR, REASON_PERSON, ObstacleScan
from pymavlink import mavutil

from mavlink_bridge.bridge import MavlinkBridge
from mavlink_bridge.config import BridgeConfig

CLEAR = 1001


@dataclass
class FakeObstacleReader:
    scan: Optional[ObstacleScan]

    def read(self) -> Optional[ObstacleScan]:
        return self.scan


def scan(distances=(CLEAR,) * 11, reason=REASON_CLEAR, age_s=0.0):
    padded = tuple(distances) + (NO_DATA_CM,) * (OBSTACLE_BINS - len(distances))
    return ObstacleScan(time.monotonic_ns() - int(age_s * 1e9), -25.0, 5.0, 20, 1000, reason, padded)


def make_bridge(obstacle_scan, **overrides):
    bridge = MavlinkBridge(BridgeConfig(**overrides), cv_reader=MagicMock(),
                           obstacle_reader=FakeObstacleReader(obstacle_scan))
    bridge._master = MagicMock()
    return bridge


def test_fresh_scan_is_forwarded_as_is():
    person = scan(distances=(CLEAR,) * 5 + (320, 320) + (CLEAR,) * 4, reason=REASON_PERSON)
    report = make_bridge(person)._compute_obstacles()
    assert report.distances_cm == person.distances_cm
    assert report.braking is True and report.failsafe is False
    assert report.status == "person ahead"


def test_clear_scan_does_not_brake():
    report = make_bridge(scan())._compute_obstacles()
    assert report.braking is False
    assert report.status == "path clear"


def test_no_scan_at_all_is_reported_as_an_obstacle_ahead():
    report = make_bridge(None)._compute_obstacles()
    assert report.failsafe is True and report.braking is True
    covered = [d for d in report.distances_cm if d != NO_DATA_CM]
    assert len(covered) == 11 and set(covered) == {150}  # 53 deg in 5 deg bins, like cv_node
    assert report.increment_deg == 5.0
    assert report.angle_offset_deg == pytest.approx(-25.0)  # on PX4's 5 deg grid
    assert report.status == "no camera data"


def test_stale_scan_is_reported_as_an_obstacle_across_the_cameras_last_known_arc():
    bridge = make_bridge(scan())
    bridge._compute_obstacles()  # learns the arc from a fresh scan
    bridge.obstacle_reader.scan = scan(age_s=1.0)
    report = bridge._compute_obstacles()
    assert report.failsafe is True
    assert report.distances_cm[:11] == (150,) * 11
    assert set(report.distances_cm[11:]) == {NO_DATA_CM}
    assert report.angle_offset_deg == pytest.approx(-25.0)
    assert report.status == "camera data stale"


def test_scan_just_inside_the_timeout_is_trusted():
    report = make_bridge(scan(age_s=0.2), obstacle_stale_timeout_s=0.4)._compute_obstacles()
    assert report.failsafe is False


def test_obstacle_distance_message_fields():
    bridge = make_bridge(scan())
    bridge._send_obstacles(bridge._compute_obstacles())
    args = bridge._master.mav.obstacle_distance_send.call_args.args
    (_time, sensor_type, distances, increment, min_cm, max_cm, increment_f, offset, frame) = args
    assert sensor_type == mavutil.mavlink.MAV_DISTANCE_SENSOR_UNKNOWN
    assert len(distances) == OBSTACLE_BINS
    assert (min_cm, max_cm) == (20, 1000)
    assert increment == 5 and increment_f == pytest.approx(5.0)
    assert offset == pytest.approx(-25.0)
    assert frame == mavutil.mavlink.MAV_FRAME_BODY_FRD


def test_statustext_once_per_change_of_what_is_braking():
    bridge = make_bridge(scan())
    statustext = bridge._master.mav.statustext_send
    for _ in range(3):
        bridge._send_obstacles(bridge._compute_obstacles())
    assert statustext.call_count == 1  # "path clear", once
    bridge.obstacle_reader.scan = scan(distances=(150,) * 11, reason=REASON_PERSON)
    for _ in range(3):
        bridge._send_obstacles(bridge._compute_obstacles())
    assert statustext.call_count == 2
    severity, text = statustext.call_args.args
    assert severity == mavutil.mavlink.MAV_SEVERITY_WARNING
    assert text == b"JN10 brake: person ahead"
    assert len(text) <= 50


def test_rc_brake_can_be_turned_off():
    bridge = MavlinkBridge(BridgeConfig(rc_brake_enabled=False), cv_reader=MagicMock())
    assert bridge.obstacle_reader is None


def test_setpoint_loop_sends_the_obstacle_report_every_tick():
    bridge = make_bridge(scan(), setpoint_rate_hz=1000.0)
    bridge.cv_reader.read.return_value = None
    sent = []

    def count(*_args):
        sent.append(1)
        if len(sent) >= 3:
            bridge.stop()

    bridge._master.mav.obstacle_distance_send.side_effect = count
    bridge._last_fc_heartbeat_mono = time.monotonic()
    bridge._setpoint_loop()
    assert len(sent) == 3
    assert bridge._master.mav.set_position_target_local_ned_send.call_count == 3


def test_end_to_end_through_real_shared_memory():
    import uuid

    from j10_shm_protocol import ObstacleScanReader, ObstacleScanWriter

    name = f"j10_test_{uuid.uuid4().hex[:12]}"
    writer = ObstacleScanWriter(name=name)
    try:
        writer.write(-25.0, 5.0, 20, 1000, (CLEAR,) * 6 + (240,) + (CLEAR,) * 4, REASON_PERSON)
        bridge = MavlinkBridge(BridgeConfig(), cv_reader=MagicMock(),
                               obstacle_reader=ObstacleScanReader(name=name))
        report = bridge._compute_obstacles()
        assert report.distances_cm[6] == 240
        assert report.status == "person ahead"
    finally:
        writer.close()
        writer.unlink()


# -- flight controller identity / mode request ----------------------------------------------

def test_autopilot_is_named_in_the_log():
    assert MavlinkBridge.autopilot_name(mavutil.mavlink.MAV_AUTOPILOT_PX4) == "PX4"
    assert MavlinkBridge.autopilot_name(mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA) == "ArduPilot"


@pytest.mark.parametrize("autopilot, mode", [
    (mavutil.mavlink.MAV_AUTOPILOT_PX4, "OFFBOARD"),
    (mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, "GUIDED"),
])
def test_opt_in_mode_request_asks_for_the_autopilots_own_mode(autopilot, mode):
    bridge = make_bridge(scan(), auto_request_offboard_mode=True)
    bridge._request_offboard_mode(autopilot)
    bridge._master.set_mode.assert_called_once_with(mode)


def test_mode_is_never_requested_by_default():
    assert BridgeConfig().auto_request_offboard_mode is False
