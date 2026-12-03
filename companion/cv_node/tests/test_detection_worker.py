"""DetectionWorker and DetectionPublisher with a fake detector and a fake thermometer —
the thermal gate, latest-frame-wins handoff, and output files, with no model involved."""

import json
import time

import numpy as np

from cv_node.config import CVNodeConfig
from cv_node.detection import Detection
from cv_node.detection_output import DetectionPublisher, annotate
from cv_node.detection_worker import DetectionWorker

PERSON = Detection("person", 0.9, 0.25, 0.25, 0.75, 0.75)


class FakeDetector:
    def __init__(self, detections=(PERSON,), fail=False):
        self.detections = list(detections)
        self.fail = fail
        self.frames = []
        self.closed = False

    def detect(self, frame):
        self.frames.append(frame)
        if self.fail:
            raise RuntimeError("boom")
        return list(self.detections)

    def close(self):
        self.closed = True


class RecordingSink:
    def __init__(self):
        self.results = []

    def publish(self, result, frame):
        self.results.append(result)


def frame(value=0):
    return np.full((24, 32, 3), value, dtype=np.uint8)


def wait_for(predicate, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.005)
    return False


def test_process_returns_and_publishes_the_detections():
    sink = RecordingSink()
    worker = DetectionWorker(FakeDetector(), CVNodeConfig(), sink=sink, read_temp_c=lambda: 50.0)
    result = worker.process(frame())
    assert result.detections == (PERSON,)
    assert result.thermal_paused is False
    assert result.cpu_temp_c == 50.0
    assert worker.latest() is result
    assert sink.results == [result]


def test_thermal_gate_pauses_then_resumes_with_hysteresis():
    temps = iter([60.0, 76.0, 72.0, 67.0])
    detector = FakeDetector()
    config = CVNodeConfig(detect_temp_pause_c=75.0, detect_temp_resume_c=68.0)
    worker = DetectionWorker(detector, config, read_temp_c=lambda: next(temps))

    paused = [worker.process(frame()).thermal_paused for _ in range(4)]

    # 72 C is below the pause point but above the resume point: still paused.
    assert paused == [False, True, True, False]
    assert len(detector.frames) == 2  # no inference at all while paused


def test_no_thermal_sensor_never_pauses():
    worker = DetectionWorker(FakeDetector(), CVNodeConfig(), read_temp_c=lambda: None)
    result = worker.process(frame())
    assert result.thermal_paused is False
    assert result.cpu_temp_c is None


def test_a_failing_sink_does_not_lose_the_result():
    class BrokenSink:
        def publish(self, result, frame):
            raise OSError("disk full")

    worker = DetectionWorker(FakeDetector(), CVNodeConfig(), sink=BrokenSink(), read_temp_c=lambda: None)
    result = worker.process(frame())
    assert worker.latest() is result


def test_thread_processes_submitted_frames_and_stops_cleanly():
    detector = FakeDetector()
    worker = DetectionWorker(detector, CVNodeConfig(detect_max_rate_hz=1000.0), read_temp_c=lambda: None)
    worker.start()
    worker.submit(frame(7))
    assert wait_for(lambda: worker.latest() is not None)
    worker.stop()
    assert detector.frames[0][0, 0, 0] == 7
    assert detector.closed is True


def test_thread_survives_a_detector_exception():
    detector = FakeDetector(fail=True)
    worker = DetectionWorker(detector, CVNodeConfig(detect_max_rate_hz=1000.0), read_temp_c=lambda: None)
    worker.start()
    worker.submit(frame())
    assert wait_for(lambda: len(detector.frames) == 1)
    detector.fail = False
    worker.submit(frame())
    assert wait_for(lambda: worker.latest() is not None)
    worker.stop()


def test_rate_ceiling_drops_intermediate_frames_and_keeps_the_newest():
    detector = FakeDetector()
    worker = DetectionWorker(detector, CVNodeConfig(detect_max_rate_hz=4.0), read_temp_c=lambda: None)
    worker.start()
    worker.submit(frame(10))
    assert wait_for(lambda: len(detector.frames) == 1)
    # All arrive inside the 250 ms the worker is idling. Far apart, so each one is a
    # changed picture and not skipped as unchanged.
    for value in (80, 150, 220):
        worker.submit(frame(value))
    assert wait_for(lambda: len(detector.frames) == 2)
    worker.stop()
    assert [f[0, 0, 0] for f in detector.frames] == [10, 220]


def make_result(worker_detections=(PERSON,)):
    worker = DetectionWorker(FakeDetector(worker_detections), CVNodeConfig(), read_temp_c=lambda: 55.5)
    return worker.process(frame())


def test_publisher_writes_status_json(tmp_path):
    status = tmp_path / "detections.json"
    publisher = DetectionPublisher(CVNodeConfig(detect_status_path=str(status)))
    publisher.publish(make_result(), frame())

    data = json.loads(status.read_text(encoding="utf-8"))
    assert data["detections"] == [{"label": "person", "score": 0.9, "box": [0.25, 0.25, 0.75, 0.75]}]
    assert data["cpu_temp_c"] == 55.5
    assert data["thermal_paused"] is False
    assert not status.with_suffix(".tmp").exists()


def test_publisher_tolerates_a_missing_status_directory(tmp_path):
    config = CVNodeConfig(detect_status_path=str(tmp_path / "nope" / "detections.json"))
    DetectionPublisher(config).publish(make_result(), frame())  # e.g. /dev/shm on Windows


def test_snapshots_are_rate_limited_and_only_taken_on_detections(tmp_path):
    config = CVNodeConfig(detect_status_path="", detect_snapshot_dir=str(tmp_path),
                          detect_snapshot_min_interval_s=60.0)
    publisher = DetectionPublisher(config)
    publisher.publish(make_result(()), frame())
    assert list(tmp_path.glob("*.jpg")) == []
    publisher.publish(make_result(), frame())
    publisher.publish(make_result(), frame())
    assert len(list(tmp_path.glob("*.jpg"))) == 1


def test_snapshot_directory_is_capped(tmp_path):
    for i in range(5):
        (tmp_path / f"detect-20000101-00000{i}-000.jpg").write_bytes(b"old")
    config = CVNodeConfig(detect_status_path="", detect_snapshot_dir=str(tmp_path),
                          detect_snapshot_min_interval_s=0.0, detect_snapshot_max_files=3)
    DetectionPublisher(config).publish(make_result(), frame())

    remaining = sorted(p.name for p in tmp_path.glob("*.jpg"))
    assert len(remaining) == 3
    assert remaining[0] == "detect-20000101-000003-000.jpg"  # the oldest three went


def test_publisher_logs_only_when_the_picture_changes(tmp_path, caplog):
    publisher = DetectionPublisher(CVNodeConfig(detect_status_path=""))
    with caplog.at_level("INFO", logger="j10.cv_node.detection"):
        for detections in ((PERSON,), (PERSON,), (PERSON,), (), ()):
            publisher.publish(make_result(detections), frame())
    messages = [r.getMessage() for r in caplog.records]
    assert len(messages) == 2
    assert messages[0].startswith("detected: 1 person")
    assert messages[1] == "nothing detected"


def test_annotate_draws_on_a_copy_and_accepts_grayscale():
    original = frame()
    drawn = annotate(original, [PERSON])
    assert not original.any()
    assert drawn.any()
    assert annotate(np.zeros((24, 32), dtype=np.uint8), [PERSON]).shape == (24, 32, 3)


# --- skipping unchanged pictures ------------------------------------------------------

CELLS = 64 * 48  # pixels in the small copy the change check compares


def scene(cells=0, value=200):
    """A 320x240 camera frame: mid-grey, with ``cells`` bright 5x5 blocks (something
    walking in), filled row by row from the top left. A 5x5 block is exactly one pixel
    of the 64x48 comparison copy, so ``cells / CELLS`` is the changed fraction."""
    img = np.full((240, 320, 3), 90, dtype=np.uint8)
    for i in range(cells):
        r, c = divmod(i, 64)
        img[r * 5:(r + 1) * 5, c * 5:(c + 1) * 5] = value
    return img


def skipping(detector=None, temps=None, **overrides):
    temps = iter(temps) if temps is not None else None
    config = CVNodeConfig(**{"detect_recheck_s": 1000.0, **overrides})
    worker = DetectionWorker(detector or FakeDetector(), config,
                             read_temp_c=(lambda: next(temps)) if temps else (lambda: None))
    return worker


def test_unchanged_picture_reissues_the_last_answer_without_inference():
    detector = FakeDetector()
    worker = skipping(detector)
    first = worker.process(scene(), allow_skip=True)
    second = worker.process(scene(), allow_skip=True)

    assert len(detector.frames) == 1
    assert first.reused is False and second.reused is True
    assert second.detections == first.detections == (PERSON,)
    assert second.inference_ms == 0.0
    assert second.monotonic_time >= first.monotonic_time  # fresh, so it still vouches
    assert worker.latest() is second


def test_scene_cells_are_exact_fractions_of_the_comparison_copy():
    from cv_node.detection_worker import changed_fraction, small_gray

    base = small_gray(scene())
    for cells in (1, 20, 31, 154):
        assert changed_fraction(small_gray(scene(cells=cells)), base, 20) == cells / CELLS


def test_changed_picture_runs_the_detector():
    detector = FakeDetector()
    worker = skipping(detector)
    worker.process(scene(), allow_skip=True)
    result = worker.process(scene(cells=154), allow_skip=True)  # 5% of the view changed
    assert len(detector.frames) == 2
    assert result.reused is False


def test_sensor_noise_sized_change_is_still_unchanged():
    detector = FakeDetector()
    worker = skipping(detector)
    worker.process(scene(), allow_skip=True)
    noisy = scene().astype(np.int16) + np.random.default_rng(0).integers(-8, 9, scene().shape)
    worker.process(np.clip(noisy, 0, 255).astype(np.uint8), allow_skip=True)
    worker.process(scene(cells=20), allow_skip=True)  # 0.65%: under the 1% bar
    assert len(detector.frames) == 1


def test_slow_creep_adds_up_against_the_last_inferred_frame():
    # Each step changes 20 cells (0.65%) more than the one before: under the 1% bar step
    # by step, but compared with the frame the detector last ran on it adds up.
    detector = FakeDetector()
    worker = skipping(detector)
    worker.process(scene(), allow_skip=True)
    reused = [worker.process(scene(cells=20 * i), allow_skip=True).reused for i in (1, 2, 3)]
    assert reused == [True, False, True]  # 1.3% after two steps: the detector runs again
    assert len(detector.frames) == 2


def test_detector_reruns_after_recheck_s_even_if_nothing_changed():
    detector = FakeDetector()
    worker = skipping(detector, detect_recheck_s=0.05)
    worker.process(scene(), allow_skip=True)
    assert worker.process(scene(), allow_skip=True).reused is True
    time.sleep(0.06)
    assert worker.process(scene(), allow_skip=True).reused is False
    assert len(detector.frames) == 2


def test_a_thermal_pause_forgets_the_last_answer():
    detector = FakeDetector()
    worker = skipping(detector, temps=[50.0, 76.0, 60.0],
                      detect_temp_pause_c=75.0, detect_temp_resume_c=68.0)
    worker.process(scene(), allow_skip=True)
    assert worker.process(scene(), allow_skip=True).thermal_paused is True
    after = worker.process(scene(), allow_skip=True)  # same picture, but nothing to re-issue
    assert after.reused is False and after.thermal_paused is False
    assert len(detector.frames) == 2


def test_a_failed_inference_does_not_become_reusable():
    detector = FakeDetector(fail=True)
    worker = skipping(detector)
    try:
        worker.process(scene(), allow_skip=True)
    except RuntimeError:
        pass
    detector.fail = False
    assert worker.process(scene(), allow_skip=True).reused is False


def test_skipping_can_be_turned_off():
    detector = FakeDetector()
    worker = skipping(detector, detect_skip_unchanged=False)
    for _ in range(3):
        assert worker.process(scene(), allow_skip=True).reused is False
    assert len(detector.frames) == 3


def test_direct_calls_always_run_the_detector():
    # The j10-detect CLI measures the detector: it must never get a re-issued answer.
    detector = FakeDetector()
    worker = skipping(detector)
    for _ in range(3):
        worker.process(scene())
    assert len(detector.frames) == 3


def test_a_reissued_person_keeps_the_person_stop_on():
    from cv_node.person_guard import PersonGuard

    worker = skipping(FakeDetector())
    guard = PersonGuard(CVNodeConfig())
    worker.process(scene(), allow_skip=True)
    reissued = worker.process(scene(), allow_skip=True)
    assert reissued.reused is True
    assert guard.check(reissued, reissued.monotonic_time, ["center"]) == "person ahead"


def test_thread_skips_a_still_picture_and_wakes_on_a_change():
    detector = FakeDetector()
    worker = DetectionWorker(detector, CVNodeConfig(detect_max_rate_hz=20.0, detect_recheck_s=1000.0),
                             read_temp_c=lambda: None)
    worker.start()
    deadline = time.monotonic() + 0.5
    while time.monotonic() < deadline:  # 0.5 s of the same picture at the camera's 8 Hz+
        worker.submit(scene())
        time.sleep(0.02)
    assert len(detector.frames) == 1
    assert worker.latest().reused is True
    worker.submit(scene(cells=600))  # ~20% of the view
    assert wait_for(lambda: len(detector.frames) == 2)
    worker.stop()


def test_reissued_results_are_published_but_never_snapshotted(tmp_path):
    status = tmp_path / "detections.json"
    snaps = tmp_path / "snaps"
    config = CVNodeConfig(detect_status_path=str(status), detect_snapshot_dir=str(snaps),
                          detect_snapshot_min_interval_s=0.0, detect_recheck_s=1000.0)
    worker = DetectionWorker(FakeDetector(), config, sink=DetectionPublisher(config), read_temp_c=lambda: None)
    worker.process(scene(), allow_skip=True)
    worker.process(scene(), allow_skip=True)
    assert len(list(snaps.glob("*.jpg"))) == 1
    assert json.loads(status.read_text(encoding="utf-8"))["reused"] is True
