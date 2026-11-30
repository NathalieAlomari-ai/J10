"""ProximityBuilder against hand-built decisions and detections: no camera, model or
thread. What ArduPilot gets told is ahead, in each case the module docstring lists."""

import math

import pytest
from j10_shm_protocol import (REASON_BLOCKED, REASON_CLEAR, REASON_FEATURELESS, REASON_PERSON,
                              REASON_PERSON_CHECK_UNAVAILABLE)

from cv_node.config import CVNodeConfig
from cv_node.detection import Detection
from cv_node.detection_worker import DetectionResult
from cv_node.obstacle_avoidance import NavDecision, ZoneDensities
from cv_node.proximity import ProximityBuilder, bin_layout, person_distance_m

NOW = 1000.0
CONFIG = CVNodeConfig()


def decision(zone="center"):
    blocked = zone in ("blocked", "featureless")
    return NavDecision(0.0 if blocked else 0.25, 0.0, 0.0, 0.0, blocked=blocked, chosen_zone=zone,
                       densities=ZoneDensities(0.05, 0.05, 0.05))


def result(*detections, at=NOW, thermal_paused=False):
    return DetectionResult(0.0, tuple(detections), 50.0, 60.0, thermal_paused, monotonic_time=at)


def person(x_min=0.4, x_max=0.6, y_min=0.2, y_max=0.7, label="person"):
    return Detection(label, 0.9, x_min, y_min, x_max, y_max)


def build(zone="center", **kwargs):
    return ProximityBuilder(CONFIG).build(decision(zone), NOW, **kwargs)


def clear_cm(scan):
    return scan.max_distance_cm + 1


# -- geometry --------------------------------------------------------------------------------

def test_bins_cover_the_camera_view_symmetrically_on_px4s_5_degree_grid():
    builder = ProximityBuilder(CONFIG)
    first = builder.angle_offset_deg
    last = first + (builder.bins - 1) * builder.increment_deg
    assert first == pytest.approx(-last)
    assert builder.bins % 2 == 1  # one bin centered on the nose
    assert builder.increment_deg == 5.0
    assert first % 5.0 == pytest.approx(0.0)  # every bin center on PX4's grid
    assert builder.bins * builder.increment_deg >= CONFIG.camera_hfov_deg


@pytest.mark.parametrize("hfov, bin_deg, expected", [
    (53.0, 5.0, (11, 5.0, -25.0)),
    (66.0, 5.0, (13, 5.0, -30.0)),
    (50.0, 5.0, (11, 5.0, -25.0)),  # 10 rounds to even: one more keeps the nose bin
    (10.0, 20.0, (1, 20.0, 0.0)),
])
def test_bin_layout(hfov, bin_deg, expected):
    assert bin_layout(hfov, bin_deg) == expected


def test_box_maps_to_the_bins_it_overlaps():
    builder = ProximityBuilder(CONFIG)  # 11 bins of 5 deg, centers -25..+25
    assert list(builder._bin_range(0.45, 0.55)) == [4, 5, 6]  # -2.65..+2.65 deg: nose bin +- edges
    assert list(builder._bin_range(0.48, 0.52)) == [5]
    assert list(builder._bin_range(0.0, 0.05)) == [0]  # left edge of the view
    assert list(builder._bin_range(0.95, 1.0)) == [10]


def test_person_distance_from_box_height():
    # Similar triangles: 1.7 m filling half of a 41 deg view is ~4.5 m away.
    expected = 1.7 / (2 * math.tan(math.radians(41) / 2) * 0.5)
    assert person_distance_m(person(y_min=0.2, y_max=0.7), CONFIG) == pytest.approx(expected)
    assert 4.4 < expected < 4.7


def test_cut_off_person_uses_width_when_it_says_nearer():
    # Head and feet out of frame: the height says "~2.3 m" but they're closer than that.
    close = person(x_min=0.35, x_max=0.65, y_min=0.0, y_max=1.0)
    by_width = 0.45 / (2 * math.tan(math.radians(53) / 2) * 0.3)
    assert person_distance_m(close, CONFIG) == pytest.approx(by_width)
    assert by_width < 1.7 / (2 * math.tan(math.radians(41) / 2) * 1.0)


def test_cut_off_person_never_reads_farther_than_by_height():
    # A wide box (arms out) cut off by the frame: width would say "near", height nearer still.
    wide = person(x_min=0.0, x_max=1.0, y_min=0.0, y_max=0.4)
    assert person_distance_m(wide, CONFIG) == pytest.approx(min(
        1.7 / (2 * math.tan(math.radians(41) / 2) * 0.4),
        0.45 / (2 * math.tan(math.radians(53) / 2) * 1.0)))


# -- what gets reported ----------------------------------------------------------------------

def test_open_view_without_person_check_is_all_clear():
    scan = build()
    assert set(scan.distances_cm) == {clear_cm(scan)}
    assert scan.reason == REASON_CLEAR
    assert scan.nearest_m is None


@pytest.mark.parametrize("zone, reason", [("featureless", REASON_FEATURELESS), ("blocked", REASON_BLOCKED)])
def test_whole_frame_stops_hold_the_drone_at_the_avoid_margin(zone, reason):
    scan = build(zone)
    assert set(scan.distances_cm) == {150}  # brake_distance_m everywhere
    assert scan.reason == reason


def test_person_is_reported_at_their_estimated_distance_in_their_direction():
    builder = ProximityBuilder(CONFIG)
    scan = builder.build(decision(), NOW, person_check=True,
                         detection=result(person(x_min=0.0, x_max=0.25, y_min=0.2, y_max=0.7)))
    left = [i for i, d in enumerate(scan.distances_cm) if d < clear_cm(scan)]
    assert left and max(left) < builder.bins // 2  # on the left side only
    assert scan.distances_cm[0] == pytest.approx(455, abs=2)
    assert scan.reason == REASON_PERSON


def test_far_person_beyond_max_range_is_clear():
    tiny = person(y_min=0.5, y_max=0.55)  # ~45 m by height
    scan = build(person_check=True, detection=result(tiny))
    assert scan.reason == REASON_CLEAR


def test_other_classes_are_ignored():
    scan = build(person_check=True, detection=result(person(label="chair")))
    assert scan.reason == REASON_CLEAR


@pytest.mark.parametrize("detection", [None, result(at=NOW - 2.0), result(thermal_paused=True)])
def test_person_check_unavailable_holds_the_drone(detection):
    scan = build(person_check=True, detection=detection)
    assert set(scan.distances_cm) == {150}
    assert scan.reason == REASON_PERSON_CHECK_UNAVAILABLE


def test_nearest_obstacle_decides_the_reason():
    close = person(x_min=0.2, x_max=0.8, y_min=0.0, y_max=1.0)  # cut off: ~0.75 m by width
    scan = build("featureless", person_check=True, detection=result(close))
    assert min(scan.distances_cm) == pytest.approx(75, abs=2)
    assert scan.reason == REASON_PERSON
    assert max(scan.distances_cm) == 150  # the rest of the view: still "can't see"


def test_a_farther_person_does_not_hide_a_nearer_stop():
    far = person(y_min=0.3, y_max=0.5)  # ~11 m by height: beyond range anyway
    near = person(x_min=0.0, x_max=0.3, y_min=0.1, y_max=0.9)  # ~2.8 m
    scan = build(person_check=True, detection=result(far, near))
    assert scan.reason == REASON_PERSON
    assert min(scan.distances_cm) == pytest.approx(284, abs=2)


def test_person_is_held_after_a_missed_detection_then_released():
    builder = ProximityBuilder(CONFIG)  # detect_person_hold_s = 2.0
    seen = builder.build(decision(), NOW, person_check=True, detection=result(person(), at=NOW))
    assert seen.reason == REASON_PERSON
    missed = builder.build(decision(), NOW + 1.0, person_check=True, detection=result(at=NOW + 1.0))
    assert missed.distances_cm == seen.distances_cm
    gone = builder.build(decision(), NOW + 2.5, person_check=True, detection=result(at=NOW + 2.5))
    assert gone.reason == REASON_CLEAR


def test_distances_stay_inside_what_ardupilot_accepts():
    point_blank = person(x_min=0.0, x_max=1.0, y_min=0.0, y_max=1.0)  # ~0.45 m
    scan = build(person_check=True, detection=result(point_blank))
    assert min(scan.distances_cm) > scan.min_distance_cm
    assert max(scan.distances_cm) == clear_cm(scan) or max(scan.distances_cm) <= scan.max_distance_cm


def test_brake_distance_follows_config():
    scan = ProximityBuilder(CVNodeConfig(brake_distance_m=2.0)).build(decision("blocked"), NOW)
    assert set(scan.distances_cm) == {200}
