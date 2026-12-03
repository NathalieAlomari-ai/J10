"""The PX4 setup check the bridge runs on first connect: it must flag every setting that
would make the RC brake silently do nothing, and never change anything on the FC."""

import time
from unittest.mock import MagicMock

from mavlink_bridge.bridge import CBRK_USB_CHK_KEY, MavlinkBridge
from mavlink_bridge.config import BridgeConfig


class FakeReader:
    def read(self):
        return None


def make_bridge(params: dict, serial_port: str = "/dev/serial0") -> MavlinkBridge:
    bridge = MavlinkBridge(BridgeConfig(serial_port=serial_port, rc_brake_enabled=False),
                           cv_reader=FakeReader())
    bridge._master = MagicMock()
    bridge._master.target_system = 1
    bridge._master.target_component = 1
    bridge._last_fc_heartbeat_mono = time.monotonic()
    bridge._read_param = lambda name, timeout_s=1.5: params.get(name)
    return bridge


GOOD = {"CP_DIST": 1.1, "CP_GO_NO_DATA": 1.0, "CBRK_USB_CHK": float(CBRK_USB_CHK_KEY)}


def test_good_setup_has_no_problems():
    assert make_bridge(GOOD)._check_px4_params() == []


def test_collision_prevention_off_is_flagged():
    problems = make_bridge({**GOOD, "CP_DIST": -1.0})._check_px4_params()
    assert any("CP_DIST" in p for p in problems)


def test_cp_dist_must_sit_just_above_the_cant_see_distance():
    # PX4 SITL: obstacle exactly at CP_DIST creeps, well inside it pushes back.
    # "Can't see" is reported at 1.0 m: CP_DIST at it, well above it or below it is wrong.
    for bad in (1.0, 1.5, 0.8):
        problems = make_bridge({**GOOD, "CP_DIST": bad})._check_px4_params()
        assert any("CP_DIST" in p for p in problems), bad


def test_front_only_camera_needs_go_no_data():
    problems = make_bridge({**GOOD, "CP_GO_NO_DATA": 0.0})._check_px4_params()
    assert any("CP_GO_NO_DATA" in p for p in problems)


def test_usb_link_warns_that_px4_wont_arm():
    params = {**GOOD, "CBRK_USB_CHK": 0.0}
    assert make_bridge(params, "/dev/ttyACM0")._check_px4_params()
    # On TELEM2 the USB breaker doesn't matter.
    assert make_bridge(params, "/dev/serial0")._check_px4_params() == []


def test_unreadable_params_dont_crash_or_claim_ok():
    assert make_bridge({})._check_px4_params() == []


def test_check_never_writes_to_the_fc():
    bridge = make_bridge({**GOOD, "CP_DIST": -1.0})
    bridge._check_px4_params()
    bridge._master.mav.param_set_send.assert_not_called()
    bridge._master.set_mode.assert_not_called()


def _hb(src_system, mav_type, autopilot):
    msg = MagicMock()
    msg.type, msg.autopilot = mav_type, autopilot
    msg.get_srcSystem.return_value = src_system
    msg.get_srcComponent.return_value = 1
    return msg


def test_connect_ignores_forwarded_ground_station_heartbeats():
    # PX4 forwards the ground station's heartbeat (over PW-LINK) to the Pi's link; it
    # can arrive before the FC's own. The bridge must lock onto the autopilot.
    bridge = make_bridge(GOOD)
    gcs = _hb(255, 6, 8)        # MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID
    fc = _hb(1, 2, 12)          # quadrotor, MAV_AUTOPILOT_PX4
    bridge._master.recv_match.side_effect = [gcs, gcs, fc]
    assert bridge._wait_autopilot_heartbeat(1.0) is fc
