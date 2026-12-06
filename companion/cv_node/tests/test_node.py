"""End-to-end through CVNode, with a fake writer (records calls, touches no real shared
memory) and SyntheticFrameSource (no camera hardware). Mirrors the dependency-injection
pattern mavlink_bridge's tests use for MavlinkBridge."""

import time
from dataclasses import dataclass, field
from typing import List, Tuple

import numpy as np
import pytest

from cv_node.camera import SyntheticFrameSource
from cv_node.config import CVNodeConfig
from cv_node.detection import Detection
from cv_node.detection_worker import DetectionResult
from cv_node.node import CVNode


@dataclass
class FakeObstacleWriter:
    scans: list = field(default_factory=list)
    closed: bool = False

    def write(self, angle_offset_deg, increment_deg, min_distance_cm, max_distance_cm,
              distances_cm, reason=0):
        self.scans.append((tuple(distances_cm), reason))

    def close(self) -> None:
        self.closed = True


@dataclass
class FakeWriter:
    calls: List[Tuple[float, float, float, float, bool]] = field(default_factory=list)
    closed: bool = False

    def write(self, vx: float, vy: float, vz: float, yaw_rate: float, valid: bool = True) -> None:
        self.calls.append((vx, vy, vz, yaw_rate, valid))

    def close(self) -> None:
        self.closed = True


def _blank_frame(h=120, w=120) -> np.ndarray:
    return np.full((h, w), 128, dtype=np.uint8)


def _stripes(h=120, w=40, period=8) -> np.ndarray:
    # See the identical helper's docstring in test_obstacle_avoidance.py: coarse stripes,
    # not a single-pixel checkerboard, for a clean/unambiguous Canny response.
    x = np.arange(w)
    pattern = ((x // max(period // 2, 1)) % 2 * 255).astype(np.uint8)
    return np.tile(pattern, (h, 1))


def make_node(frames, **config_overrides) -> tuple[CVNode, FakeWriter]:
    config = CVNodeConfig(write_rate_hz=1000.0, roi_top_frac=0.0, roi_bottom_frac=1.0, **config_overrides)
    writer = FakeWriter()
    source = SyntheticFrameSource(frames)
    node = CVNode(config, frame_source=source, writer=writer, obstacle_writer=FakeObstacleWriter())
    return node, writer


def test_run_writes_one_command_per_iteration():
    node, writer = make_node([_blank_frame()])
    node.run(max_iterations=5)
    assert len(writer.calls) == 5
    assert all(call[4] is True for call in writer.calls)  # valid=True on every real tick


def _corridor_frame() -> np.ndarray:
    # Textured walls left and right, open center: what an actual clear hallway looks like
    # to this heuristic. Unlike a blank frame, it has edges -- so it isn't "featureless".
    frame = _blank_frame()
    frame[:, 0:40] = _stripes()
    frame[:, 80:120] = _stripes()
    return frame


def test_corridor_scene_commands_forward_center():
    node, writer = make_node([_corridor_frame()])
    node.run(max_iterations=3)
    vx, vy, vz, yaw_rate, valid = writer.calls[-1]
    assert vx > 0.0
    assert yaw_rate == 0.0


def test_blank_scene_stops_instead_of_flying_forward():
    # A blank wall filling the view used to read as "center is clear" and fly into it.
    node, writer = make_node([_blank_frame()])
    node.run(max_iterations=3)
    vx, vy, vz, yaw_rate, valid = writer.calls[-1]
    assert (vx, vy, vz, yaw_rate) == (0.0, 0.0, 0.0, 0.0)
    assert valid is True  # a deliberate stop by the node, not a failure for the bridge


def test_stop_is_immediate_not_smoothed():
    # Smoothing is for maneuvering. A stop must land on the very next command, not ease
    # out over several ticks while the drone keeps closing on whatever triggered it.
    node, writer = make_node([_corridor_frame()])
    node.run(max_iterations=5)
    assert writer.calls[-1][0] > 0.0  # cruising

    node.frame_source = SyntheticFrameSource([_blank_frame()])
    node.run(max_iterations=1)
    assert writer.calls[-1][0] == 0.0
    assert writer.calls[-1][3] == 0.0


def test_resuming_after_a_stop_ramps_up_from_zero():
    node, writer = make_node([_blank_frame()])
    node.run(max_iterations=1)
    assert writer.calls[-1][0] == 0.0

    node.frame_source = SyntheticFrameSource([_corridor_frame()])
    node.run(max_iterations=1)
    resumed_vx = writer.calls[-1][0]
    assert 0.0 < resumed_vx < node.config.cruise_vx_mps


def test_camera_failure_skips_the_tick_without_crashing():
    node, writer = make_node([])  # SyntheticFrameSource with no frames -> read() is None
    node.run(max_iterations=3)
    assert writer.calls == []  # nothing written -- bridge's staleness failsafe covers this


def test_smoothing_ramps_into_a_step_change_instead_of_jumping():
    # One tick on a blank (straight-ahead, yaw_rate=0) scene to establish a baseline, then
    # switch to a scene that commands a hard turn. The very next output should move
    # *toward* the new target, not land on it in one step -- that's what EMA smoothing is
    # for. (The smoother's cold-start behavior -- no damping on the first-ever sample -- is
    # covered separately in test_smoothing.py; this test is about a change mid-flight.)
    blank = _blank_frame()
    turning = _blank_frame()
    # Obstacle spans left AND center, right is clear -- an unambiguous "turn right" case.
    # (A dense left zone alone, with center still clear, correctly stays "go straight":
    # a peripheral obstacle the vehicle isn't heading toward doesn't warrant a turn --
    # that's the hysteresis logic in decide() working as intended, not a case that
    # exercises smoothing on a step change.)
    turning[:, 0:80] = _stripes(120, 80)

    config_overrides = dict(clear_margin=0.0, ema_alpha=0.3, blur_ksize=1)
    node, writer = make_node([blank], **config_overrides)
    node.run(max_iterations=1)
    assert writer.calls[0][3] == 0.0  # baseline: straight, no yaw

    node.frame_source = SyntheticFrameSource([turning])
    node.run(max_iterations=1)
    target_yaw = node.config.turn_yaw_rate_rps
    stepped_yaw = writer.calls[1][3]

    assert 0.0 < stepped_yaw < target_yaw


def test_close_writes_invalid_marker_then_closes_everything():
    node, writer = make_node([_blank_frame()])
    node.run(max_iterations=1)
    node.close()
    assert writer.closed is True
    vx, vy, vz, yaw_rate, valid = writer.calls[-1]
    assert valid is False
    assert (vx, vy, vz, yaw_rate) == (0.0, 0.0, 0.0, 0.0)


def test_stop_halts_the_loop():
    node, writer = make_node([_blank_frame()])
    node.stop()
    node.run()  # would spin forever at max_iterations=None if stop() didn't take effect
    assert writer.calls == []


# -- detection wiring -----------------------------------------------------------------------

class FakeDetectionWorker:
    def __init__(self, latest=None):
        self.submitted = []
        self.started = False
        self.stopped = False
        self._latest = latest

    def start(self) -> None:
        self.started = True

    def submit(self, frame) -> None:
        self.submitted.append(frame)

    def latest(self):
        return self._latest

    def stop(self) -> None:
        self.stopped = True


def _fresh_result(*detections):
    return DetectionResult(time.time(), tuple(detections), 50.0, 60.0, False,
                           monotonic_time=time.monotonic())


def _person_ahead():
    return Detection("person", 0.9, 0.4, 0.2, 0.6, 0.9)  # center of frame, 70% of its height


def make_detecting_node(latest, **config_overrides):
    worker = FakeDetectionWorker(latest)
    config = CVNodeConfig(write_rate_hz=1000.0, roi_top_frac=0.0, roi_bottom_frac=1.0, **config_overrides)
    writer = FakeWriter()
    node = CVNode(config, frame_source=SyntheticFrameSource([_corridor_frame()]), writer=writer,
                  detection_worker=worker, obstacle_writer=FakeObstacleWriter())
    return node, writer, worker


def test_person_ahead_stops_a_drone_that_would_otherwise_fly():
    node, writer, _ = make_detecting_node(_fresh_result(_person_ahead()))
    node.run(max_iterations=3)
    assert all(call[0] == 0.0 and call[3] == 0.0 for call in writer.calls)
    assert all(call[4] is True for call in writer.calls)  # a deliberate stop, not a failure


def test_clear_detection_lets_the_drone_fly():
    node, writer, _ = make_detecting_node(_fresh_result())
    node.run(max_iterations=3)
    assert writer.calls[-1][0] > 0.0


def test_no_detection_result_yet_keeps_the_drone_stopped():
    node, writer, _ = make_detecting_node(None)
    node.run(max_iterations=3)
    assert all(call[0] == 0.0 for call in writer.calls)


def test_person_stop_can_be_turned_off():
    node, writer, _ = make_detecting_node(_fresh_result(_person_ahead()), detect_person_stop=False)
    assert node.person_guard is None
    node.run(max_iterations=3)
    assert writer.calls[-1][0] > 0.0


def test_person_stop_without_person_in_labels_fails_at_startup():
    with pytest.raises(ValueError, match="person"):
        make_detecting_node(_fresh_result(), detect_labels="chair")


def test_color_frames_feed_the_detector_and_still_produce_a_command():
    color = np.full((120, 120, 3), 128, dtype=np.uint8)
    worker = FakeDetectionWorker()
    config = CVNodeConfig(write_rate_hz=1000.0)
    writer = FakeWriter()
    node = CVNode(config, frame_source=SyntheticFrameSource([color]), writer=writer,
                  detection_worker=worker, obstacle_writer=FakeObstacleWriter())

    node.run(max_iterations=3)
    node.close()

    assert worker.started is True
    assert len(worker.submitted) == 3
    assert worker.submitted[0].shape == (120, 120, 3)  # the detector gets color, not gray
    assert len([c for c in writer.calls if c[4]]) == 3  # a valid command every tick, color or not
    assert worker.stopped is True


def test_detection_is_off_by_default():
    node, _ = make_node([_blank_frame()])
    assert node.detection_worker is None


def test_enabling_detection_without_a_model_fails_at_startup(tmp_path):
    config = CVNodeConfig(detect_enabled=True, detect_model_path=str(tmp_path / "missing.tflite"),
                          detect_labels_path=str(tmp_path / "labelmap.txt"))
    with pytest.raises(FileNotFoundError):
        CVNode(config, frame_source=SyntheticFrameSource([_blank_frame()]), writer=FakeWriter(),
               obstacle_writer=FakeObstacleWriter())


# -- braking under RC: the obstacle scan for the bridge --------------------------------------

from j10_shm_protocol import REASON_CLEAR, REASON_FEATURELESS, REASON_PERSON  # noqa: E402


def test_every_tick_writes_an_obstacle_scan_alongside_the_command():
    node, writer = make_node([_corridor_frame()])
    node.run(max_iterations=3)
    scans = node.obstacle_writer.scans
    assert len(scans) == 3
    assert scans[-1][1] == REASON_CLEAR


def test_blank_view_is_reported_to_the_fc_as_an_obstacle_at_the_margin():
    node, _ = make_node([_blank_frame()])
    node.run(max_iterations=1)
    distances, reason = node.obstacle_writer.scans[-1]
    assert reason == REASON_FEATURELESS
    assert set(distances[:node.proximity.bins]) == {100}


def test_person_ahead_is_reported_to_the_fc_with_a_distance():
    node, _, _ = make_detecting_node(_fresh_result(_person_ahead()))
    node.run(max_iterations=1)
    distances, reason = node.obstacle_writer.scans[-1]
    assert reason == REASON_PERSON
    assert 150 < min(distances) < 400  # a person filling 70% of the frame: ~3.2 m


def test_rc_brake_can_be_turned_off():
    config = CVNodeConfig(rc_brake_enabled=False)
    node = CVNode(config, frame_source=SyntheticFrameSource([_corridor_frame()]), writer=FakeWriter())
    assert node.proximity is None and node.obstacle_writer is None
    node.run(max_iterations=1)  # still flies on velocity commands alone


def test_close_closes_the_obstacle_segment_too():
    node, _ = make_node([_corridor_frame()])
    node.run(max_iterations=1)
    node.close()
    assert node.obstacle_writer.closed is True


# -- live view (bench only) -------------------------------------------------------------------

def test_live_view_is_off_by_default(tmp_path):
    node, _ = make_node([_blank_frame()])
    node.run(max_iterations=2)
    assert node._view_path is None


def test_live_view_writes_a_jpeg_of_what_the_node_sees(tmp_path):
    import cv2

    view = tmp_path / "view.jpg"
    node, _, _ = make_detecting_node(_fresh_result(_person_ahead()), debug_view_path=str(view))
    node.run(max_iterations=1)
    img = cv2.imdecode(np.frombuffer(view.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
    assert img is not None and img.ndim == 3
    assert not view.with_suffix(".tmp").exists()


def test_a_broken_live_view_never_costs_the_command(tmp_path):
    node, writer = make_node([_blank_frame()], debug_view_path=str(tmp_path / "missing_dir" / "view.jpg"))
    node.run(max_iterations=3)
    assert len(writer.calls) == 3 and len(node.obstacle_writer.scans) == 3


# --- camera watchdog ------------------------------------------------------------------------

def _watch(node, timeout_s):
    """Runs the watchdog on its own thread with a fake exit; returns the exit codes list."""
    import threading
    exits = []
    t = threading.Thread(target=node._watch_camera, kwargs={"exit_fn": exits.append}, daemon=True)
    t.start()
    return exits, t


def test_the_watchdog_exits_when_the_camera_stops_delivering():
    node, _ = make_node([_blank_frame()], camera_stall_timeout_s=0.2)
    node._last_frame_at = time.monotonic()
    exits, t = _watch(node, 0.2)
    t.join(timeout=2.0)
    assert exits == [3]


def test_the_watchdog_stays_quiet_while_frames_keep_coming():
    node, _ = make_node([_blank_frame()], camera_stall_timeout_s=0.2)
    node._last_frame_at = time.monotonic()
    exits, t = _watch(node, 0.2)
    deadline = time.monotonic() + 0.6
    while time.monotonic() < deadline:
        node._tick()  # a frame every few ms, like the 8 Hz loop but faster
        time.sleep(0.02)
    node.stop()
    t.join(timeout=2.0)
    assert exits == []


def test_a_failed_read_does_not_count_as_a_frame():
    node, _ = make_node([_blank_frame()])
    node.frame_source.read = lambda: None
    node._last_frame_at = before = time.monotonic() - 10.0
    node._tick()
    assert node._last_frame_at == before
