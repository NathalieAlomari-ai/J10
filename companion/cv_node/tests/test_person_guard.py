"""PersonGuard against hand-built results and an injected clock -- no camera, model or
thread. Each test is one rule from person_guard.py's docstring."""

import pytest

from cv_node.config import CVNodeConfig
from cv_node.detection import Detection
from cv_node.detection_worker import DetectionResult
from cv_node.person_guard import PersonGuard, path_zones

NOW = 1000.0  # an arbitrary time.monotonic() reading
STRAIGHT = path_zones("center")


def make_guard(**overrides) -> PersonGuard:
    return PersonGuard(CVNodeConfig(**overrides))


def result(*detections, at=NOW, thermal_paused=False) -> DetectionResult:
    return DetectionResult(0.0, tuple(detections), 50.0, 60.0, thermal_paused, monotonic_time=at)


def person(x_min, x_max, height=0.6, label="person") -> Detection:
    return Detection(label, 0.9, x_min, 0.2, x_max, 0.2 + height)


# -- rule 1: no fresh result -> stop ----------------------------------------------------------

def test_no_result_yet_stops():
    assert make_guard().check(None, NOW, STRAIGHT) == "person check stale"


def test_stale_result_stops():
    guard = make_guard(detect_max_result_age_s=1.5)
    assert guard.check(result(at=NOW - 2.0), NOW, STRAIGHT) == "person check stale"


def test_result_without_a_timestamp_never_counts_as_fresh():
    stamped_zero = DetectionResult(0.0, (), 50.0, 60.0, False)  # monotonic_time defaults to 0.0
    assert make_guard().check(stamped_zero, NOW, STRAIGHT) == "person check stale"


def test_thermal_pause_stops_even_though_the_result_is_fresh():
    # A paused result is fresh but empty: it saw nothing because it didn't look.
    assert make_guard().check(result(thermal_paused=True), NOW, STRAIGHT) == "person check paused (CPU hot)"


def test_fresh_empty_result_is_clear():
    assert make_guard().check(result(), NOW, STRAIGHT) is None


# -- rule 2: a person in the path -> stop ----------------------------------------------------

def test_person_in_center_stops():
    assert make_guard().check(result(person(0.4, 0.6)), NOW, STRAIGHT) == "person ahead"


def test_person_straddling_into_center_stops():
    assert make_guard().check(result(person(0.2, 0.35)), NOW, STRAIGHT) == "person ahead"


def test_person_off_to_the_side_while_going_straight_is_clear():
    assert make_guard().check(result(person(0.05, 0.25)), NOW, STRAIGHT) is None


def test_person_on_the_side_the_drone_is_turning_into_stops():
    guard = make_guard()
    assert guard.check(result(person(0.05, 0.25)), NOW, path_zones("left")) == "person ahead"


def test_person_on_the_other_side_of_a_turn_is_clear():
    guard = make_guard()
    assert guard.check(result(person(0.75, 0.95)), NOW, path_zones("left")) is None


def test_other_classes_are_ignored():
    guard = make_guard(detect_labels="person,chair")
    assert guard.check(result(person(0.4, 0.6, label="chair")), NOW, STRAIGHT) is None


# -- rule 3: only people close enough count --------------------------------------------------

def test_far_away_person_is_ignored():
    guard = make_guard(detect_person_min_height_frac=0.3)
    assert guard.check(result(person(0.45, 0.5, height=0.15)), NOW, STRAIGHT) is None


def test_zero_min_height_stops_for_anyone_in_the_path():
    guard = make_guard(detect_person_min_height_frac=0.0)
    assert guard.check(result(person(0.45, 0.5, height=0.05)), NOW, STRAIGHT) == "person ahead"


# -- rule 4: hold the stop after the last sighting -------------------------------------------

def test_stop_is_held_after_the_person_leaves_the_frame():
    guard = make_guard(detect_person_hold_s=2.0)
    assert guard.check(result(person(0.4, 0.6), at=NOW), NOW, STRAIGHT) == "person ahead"
    # A fresh, empty result one second later -- e.g. one missed detection.
    assert guard.check(result(at=NOW + 1.0), NOW + 1.0, STRAIGHT) == "person ahead"
    assert guard.check(result(at=NOW + 2.5), NOW + 2.5, STRAIGHT) is None


def test_hold_is_measured_from_the_detection_not_from_re_reading_it():
    # The 8 Hz loop re-reads the same 2 Hz result many times; re-reading must not keep
    # pushing the hold forward.
    guard = make_guard(detect_person_hold_s=2.0, detect_max_result_age_s=1.5)
    sighting = result(person(0.4, 0.6), at=NOW)
    for t in (NOW, NOW + 0.5, NOW + 1.0):
        guard.check(sighting, t, STRAIGHT)
    assert guard.check(result(at=NOW + 2.1), NOW + 2.1, STRAIGHT) is None


# -- configuration ---------------------------------------------------------------------------

def test_person_stop_without_person_in_labels_fails_loudly():
    with pytest.raises(ValueError, match="person"):
        make_guard(detect_labels="chair")


@pytest.mark.parametrize("chosen, expected", [
    ("center", {"center"}),
    ("left", {"center", "left"}),
    ("right", {"center", "right"}),
])
def test_path_zones(chosen, expected):
    assert path_zones(chosen) == expected
