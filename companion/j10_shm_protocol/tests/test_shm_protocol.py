import time
import uuid

import pytest

from j10_shm_protocol import CVCommandReader, CVCommandWriter


@pytest.fixture
def shm_name():
    # unique per test so parallel test runs don't collide in /dev/shm
    return f"j10_test_{uuid.uuid4().hex[:12]}"


def test_reader_returns_none_before_writer_exists(shm_name):
    reader = CVCommandReader(name=shm_name)
    assert reader.read() is None
    reader.close()


def test_round_trip_write_then_read(shm_name):
    writer = CVCommandWriter(name=shm_name)
    reader = CVCommandReader(name=shm_name)
    try:
        writer.write(vx=0.3, vy=-0.1, vz=0.05, yaw_rate=0.2, valid=True)
        cmd = reader.read()
        assert cmd is not None
        assert cmd.vx == pytest.approx(0.3)
        assert cmd.vy == pytest.approx(-0.1)
        assert cmd.vz == pytest.approx(0.05)
        assert cmd.yaw_rate == pytest.approx(0.2)
        assert cmd.valid is True
        assert cmd.age_s() < 1.0
    finally:
        reader.close()
        writer.close()
        writer.unlink()


def test_latest_write_wins(shm_name):
    writer = CVCommandWriter(name=shm_name)
    reader = CVCommandReader(name=shm_name)
    try:
        writer.write(0.1, 0.0, 0.0, 0.0)
        writer.write(0.9, 0.0, 0.0, 0.0)
        cmd = reader.read()
        assert cmd.vx == pytest.approx(0.9)
    finally:
        reader.close()
        writer.close()
        writer.unlink()


def test_invalid_flag_round_trips(shm_name):
    writer = CVCommandWriter(name=shm_name)
    reader = CVCommandReader(name=shm_name)
    try:
        writer.write(0.1, 0.0, 0.0, 0.0, valid=False)
        cmd = reader.read()
        assert cmd.valid is False
    finally:
        reader.close()
        writer.close()
        writer.unlink()


def test_age_s_reflects_write_time(shm_name):
    writer = CVCommandWriter(name=shm_name)
    reader = CVCommandReader(name=shm_name)
    try:
        writer.write(0.0, 0.0, 0.0, 0.0)
        time.sleep(0.05)
        cmd = reader.read()
        assert cmd.age_s() >= 0.05
    finally:
        reader.close()
        writer.close()
        writer.unlink()


def test_writer_survives_stale_segment_left_by_a_crashed_writer(shm_name):
    first = CVCommandWriter(name=shm_name)
    first.write(0.5, 0.0, 0.0, 0.0)
    # simulate a crash: close() without unlink(), like a killed systemd unit
    first.close()

    second = CVCommandWriter(name=shm_name)  # must not raise FileExistsError
    reader = CVCommandReader(name=shm_name)
    try:
        second.write(0.7, 0.0, 0.0, 0.0)
        cmd = reader.read()
        assert cmd.vx == pytest.approx(0.7)
    finally:
        reader.close()
        second.close()
        second.unlink()


# -- obstacle scan ---------------------------------------------------------------------------

from j10_shm_protocol import (NO_DATA_CM, OBSTACLE_BINS, REASON_PERSON, ObstacleScanReader,  # noqa: E402
                              ObstacleScanWriter)


def test_obstacle_reader_returns_none_before_writer_exists(shm_name):
    reader = ObstacleScanReader(name=shm_name)
    assert reader.read() is None
    reader.close()


def test_obstacle_reader_returns_none_before_the_first_write(shm_name):
    writer = ObstacleScanWriter(name=shm_name)
    reader = ObstacleScanReader(name=shm_name)
    try:
        assert reader.read() is None  # created, never written: not a scan
    finally:
        reader.close()
        writer.close()
        writer.unlink()


def test_obstacle_scan_round_trip_pads_unused_bins_with_no_data(shm_name):
    writer = ObstacleScanWriter(name=shm_name)
    reader = ObstacleScanReader(name=shm_name)
    try:
        writer.write(angle_offset_deg=-24.0, increment_deg=6.0, min_distance_cm=20,
                     max_distance_cm=1000, distances_cm=[150, 1001, 1001], reason=REASON_PERSON)
        scan = reader.read()
        assert scan.angle_offset_deg == pytest.approx(-24.0)
        assert scan.increment_deg == pytest.approx(6.0)
        assert (scan.min_distance_cm, scan.max_distance_cm) == (20, 1000)
        assert scan.reason == REASON_PERSON
        assert len(scan.distances_cm) == OBSTACLE_BINS
        assert scan.distances_cm[:3] == (150, 1001, 1001)
        assert set(scan.distances_cm[3:]) == {NO_DATA_CM}
        assert scan.age_s() < 1.0
    finally:
        reader.close()
        writer.close()
        writer.unlink()


def test_obstacle_scan_keeps_the_frame_timestamp(shm_name):
    writer = ObstacleScanWriter(name=shm_name)
    reader = ObstacleScanReader(name=shm_name)
    try:
        frame_ns = time.monotonic_ns() - 2_000_000_000
        writer.write(0.0, 6.0, 20, 1000, [100], timestamp_ns=frame_ns)
        assert reader.read().age_s() >= 2.0
    finally:
        reader.close()
        writer.close()
        writer.unlink()


# -- the CV node restarting under a running reader ------------------------------------------

def _restart(writer_cls, shm_name, first):
    """What a camera node restart does to the segment: the old process goes and its
    segment with it, and the new process creates a fresh one under the same name."""
    first.close()
    first.unlink()
    return writer_cls(name=shm_name)


def test_obstacle_reader_follows_a_restarted_writer(shm_name):
    first = ObstacleScanWriter(name=shm_name)
    reader = ObstacleScanReader(name=shm_name)
    first.write(-24.5, 4.08, 20, 1000, [150] * 13)
    assert reader.read().distances_cm[0] == 150
    second = _restart(ObstacleScanWriter, shm_name, first)
    try:
        deadline = time.monotonic() + 3.0
        scan = None
        while time.monotonic() < deadline:
            second.write(-24.5, 4.08, 20, 1000, [90] * 13)  # the new node, 8 Hz-ish
            scan = reader.read()
            if scan is not None and scan.distances_cm[0] == 90:
                break
            time.sleep(0.05)
        # Within about a second: half a second of stale data, then a fresh attach.
        assert scan is not None and scan.distances_cm[0] == 90
        assert scan.age_s() < 0.5
    finally:
        reader.close()
        second.close()
        second.unlink()


def test_command_reader_follows_a_restarted_writer(shm_name):
    first = CVCommandWriter(name=shm_name)
    reader = CVCommandReader(name=shm_name)
    first.write(0.1, 0.0, 0.0, 0.0)
    assert reader.read().vx == pytest.approx(0.1)
    second = _restart(CVCommandWriter, shm_name, first)
    try:
        deadline = time.monotonic() + 3.0
        cmd = None
        while time.monotonic() < deadline:
            second.write(0.2, 0.0, 0.0, 0.0)
            cmd = reader.read()
            if cmd is not None and cmd.vx == pytest.approx(0.2):
                break
            time.sleep(0.05)
        assert cmd is not None and cmd.vx == pytest.approx(0.2)
    finally:
        reader.close()
        second.close()
        second.unlink()


def test_a_reader_with_fresh_data_never_detaches(shm_name):
    writer = ObstacleScanWriter(name=shm_name)
    reader = ObstacleScanReader(name=shm_name)
    try:
        for _ in range(20):
            writer.write(-24.5, 4.08, 20, 1000, [150] * 13)
            assert reader.read() is not None
            time.sleep(0.05)
        assert reader._shm is not None and reader._bad_since is None
    finally:
        reader.close()
        writer.close()
        writer.unlink()


def test_a_reader_exiting_never_deletes_the_writers_segment(shm_name):
    # A bridge restart must not take the camera node's live segment with it.
    import subprocess, sys, textwrap
    writer = ObstacleScanWriter(name=shm_name)
    try:
        writer.write(-24.5, 4.08, 20, 1000, [150] * 13)
        code = textwrap.dedent(f"""
            from j10_shm_protocol import ObstacleScanReader
            r = ObstacleScanReader(name={shm_name!r})
            assert r.read() is not None
        """)
        subprocess.run([sys.executable, "-c", code], check=True)  # reads, then exits
        time.sleep(1.0)  # Python's cleanup runs in a helper process, just after the exit
        fresh = ObstacleScanReader(name=shm_name)
        assert fresh.read() is not None, "the segment was deleted when the first reader exited"
        fresh.close()
    finally:
        writer.close()
        writer.unlink()


def test_a_read_that_collides_with_every_write_returns_the_last_good_scan(shm_name):
    # Writer stuck mid-update (odd seqlock counter) for the whole read: before, this read
    # returned None, which the bridge reported as "no camera data" for a tick.
    import struct
    writer = ObstacleScanWriter(name=shm_name)
    reader = ObstacleScanReader(name=shm_name)
    try:
        writer.write(-24.5, 4.08, 20, 1000, [150] * 13)
        good = reader.read()
        assert good is not None
        struct.pack_into("<I", writer._buf, 4, 999)  # odd seq: "writer mid-update"
        again = reader.read()
        assert again == good, "the last complete scan stands in"
        assert again.timestamp_ns == good.timestamp_ns, "with its own timestamp, so it ages and goes stale"
    finally:
        reader.close()
        writer.close()
        writer.unlink()
