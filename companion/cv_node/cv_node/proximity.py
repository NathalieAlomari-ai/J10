"""Proximity: what the camera sees ahead, turned into distances the FC can brake on.

Why this exists: JN-10 is flown by a pilot on RC. In the pilot's modes the flight
controller ignores the velocity commands ``CVNode`` writes (those only count in PX4's
Offboard mode). What PX4 does act on, in Position mode, is its own **collision
prevention**, fed by proximity data: "something at this angle, this far away". Given
that, it limits the pilot's stick input so the drone stops short of the obstacle, and the
pilot keeps control of everything else. (ArduPilot's "simple avoidance" in Loiter takes
the same message.)

So this module answers "how far is the nearest thing in each direction the camera
covers?" for the bridge to send as a MAVLink ``OBSTACLE_DISTANCE`` message. The camera's
view is split into bins a few degrees wide; each bin gets a distance, or "clear".

Where the distances come from (one camera, so every distance is an estimate):

- **A person**: from the size of their box. A 1.7 m person filling a known fraction of
  the frame's height is at a known distance. Too close to fit in the frame (box cut off
  at the top or bottom edge), the height under-reads, so the box's width estimates it
  instead (shoulders ~0.45 m), whichever is nearer.
- **"Can't see" or "blocked"**: obstacle avoidance's whole-frame stops (no edges at all,
  or edges everywhere) have no distance. They're reported at ``brake_distance_m``, which
  must equal PX4's ``CP_DIST``: an obstacle *at* that distance means "no closer", so the
  drone holds instead of advancing.
- **Person check unavailable** (detector lagging, or paused because the CPU is hot): the
  path can't be vouched for, so the same: reported at ``brake_distance_m``.

The same principle as everywhere else in cv_node: not being able to see is never "clear".
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, List, Optional, Tuple

from j10_shm_protocol import (REASON_BLOCKED, REASON_CLEAR, REASON_FEATURELESS, REASON_PERSON,
                              REASON_PERSON_CHECK_UNAVAILABLE)

from .config import CVNodeConfig
from .detection import Detection
from .detection_worker import DetectionResult
from .obstacle_avoidance import NavDecision
from .person_guard import PERSON_LABEL

# A box edge this close to the frame edge counts as cut off by it.
_EDGE_FRAC = 0.02


@dataclass(frozen=True)
class ProximityScan:
    angle_offset_deg: float  # center of bin 0; 0 = straight ahead, + = right
    increment_deg: float
    min_distance_cm: int
    max_distance_cm: int
    distances_cm: Tuple[int, ...]  # max_distance_cm + 1 = clear
    reason: int  # REASON_* of the nearest obstacle

    @property
    def nearest_m(self) -> Optional[float]:
        nearest = min(self.distances_cm)
        return None if nearest > self.max_distance_cm else nearest / 100.0


def person_distance_m(detection: Detection, config: CVNodeConfig) -> float:
    """Distance to a person from their box, by similar triangles (see module docstring)."""
    height = max(detection.y_max - detection.y_min, 1e-3)
    by_height = config.person_height_m / (2.0 * math.tan(math.radians(config.camera_vfov_deg) / 2.0) * height)
    cut_off = detection.y_min <= _EDGE_FRAC or detection.y_max >= 1.0 - _EDGE_FRAC
    if not cut_off:
        return by_height
    # Only part of the person is in view, so the height under-reads and by_height is
    # farther than the truth. The width doesn't depend on how much of them is in view.
    width = max(detection.x_max - detection.x_min, 1e-3)
    by_width = config.person_width_m / (2.0 * math.tan(math.radians(config.camera_hfov_deg) / 2.0) * width)
    return min(by_height, by_width)


def bin_layout(hfov_deg: float, bin_deg: float) -> Tuple[int, float, float]:
    """(bins, increment_deg, angle_offset_deg) covering ``hfov_deg`` straight ahead.

    An odd number of bins of exactly ``bin_deg``, the middle one centered on the nose, so
    every bin center is a multiple of ``bin_deg``. PX4 keeps its own obstacle map in 5
    degree bins centered the same way; at the 5 degree default the two line up one to one.
    The outer bins may reach a little past the edge of the view."""
    bins = max(1, round(hfov_deg / bin_deg))
    if bins % 2 == 0:
        bins += 1
    return bins, bin_deg, -(bins - 1) / 2.0 * bin_deg


class ProximityBuilder:
    def __init__(self, config: CVNodeConfig):
        self.config = config
        self.bins, self.increment_deg, self.angle_offset_deg = bin_layout(
            config.camera_hfov_deg, config.proximity_bin_deg)
        self.min_distance_cm = 20
        self.max_distance_cm = int(round(config.proximity_max_m * 100))
        self.brake_cm = max(int(round(config.brake_distance_m * 100)), self.min_distance_cm + 1)
        self._held_people: List[Detection] = []
        self._held_at = float("-inf")

    def _bin_range(self, x_min: float, x_max: float) -> range:
        # Normalized image x (0 = left edge) to angles, then to every bin the box
        # overlaps. The camera isn't mirrored: the left of the image is the drone's left.
        hfov = self.config.camera_hfov_deg
        left = (max(0.0, x_min) - 0.5) * hfov
        right = (min(1.0, x_max) - 0.5) * hfov
        start = self.angle_offset_deg - self.increment_deg / 2.0  # left edge of bin 0
        first = math.floor((left - start) / self.increment_deg)
        last = math.ceil((right - start) / self.increment_deg) - 1
        return range(max(first, 0), min(last, self.bins - 1) + 1)

    def _people(self, result: DetectionResult, now: float) -> Iterable[Detection]:
        people = [d for d in result.detections if d.label == PERSON_LABEL]
        if people:
            self._held_people = people
            self._held_at = result.monotonic_time
        elif now - self._held_at >= self.config.detect_person_hold_s:
            self._held_people = []
        # Held for detect_person_hold_s after the last sighting: the detector misses the
        # odd frame, and a brake that releases on every miss would pulse.
        return self._held_people

    def build(self, decision: NavDecision, now: float, person_check: bool = False,
              detection: Optional[DetectionResult] = None) -> ProximityScan:
        """``person_check``: whether people should brake the drone (detection on and
        ``detect_person_stop``). Then ``detection`` is the detector's latest result,
        ``None`` if it hasn't produced one."""
        clear = self.max_distance_cm + 1
        distances = [clear] * self.bins
        reasons = [REASON_CLEAR] * self.bins

        def mark(bins: Iterable[int], cm: int, reason: int) -> None:
            cm = min(max(cm, self.min_distance_cm + 1), clear)
            for i in bins:
                if cm < distances[i]:
                    distances[i] = cm
                    reasons[i] = reason

        everywhere = range(self.bins)
        if decision.chosen_zone == "featureless":
            mark(everywhere, self.brake_cm, REASON_FEATURELESS)
        elif decision.chosen_zone == "blocked":
            mark(everywhere, self.brake_cm, REASON_BLOCKED)

        if person_check:
            cfg = self.config
            if (detection is None or now - detection.monotonic_time > cfg.detect_max_result_age_s
                    or detection.thermal_paused):
                mark(everywhere, self.brake_cm, REASON_PERSON_CHECK_UNAVAILABLE)
            else:
                for person in self._people(detection, now):
                    cm = int(round(person_distance_m(person, cfg) * 100))
                    mark(self._bin_range(person.x_min, person.x_max), cm, REASON_PERSON)

        nearest = min(range(self.bins), key=lambda i: distances[i])
        return ProximityScan(
            angle_offset_deg=self.angle_offset_deg,
            increment_deg=self.increment_deg,
            min_distance_cm=self.min_distance_cm,
            max_distance_cm=self.max_distance_cm,
            distances_cm=tuple(distances),
            reason=reasons[nearest] if distances[nearest] < clear else REASON_CLEAR,
        )
