"""PersonGuard: turns the detector's latest result into "stop" or "carry on".

Human detection is a safety input, not only an inspection output: a person in the drone's
path stops it. This module holds only that rule, kept apart from ``CVNode`` so every case
below is tested against hand-built results and an injected clock, without a camera, a
model, or a thread.

The rule, in order:

1. **No fresh result -> stop.** With detection on, the drone only moves while it can
   vouch for its path. A result older than ``detect_max_result_age_s`` (detector lagging
   or stuck) or one the thermal gate produced (CPU too hot, inference skipped) can't do
   that. Same principle as the featureless stop in ``obstacle_avoidance``: "can't see"
   means "don't move", never "clear".
2. **A person in the path -> stop.** The path is the center zone, plus the side zone the
   drone is turning into. A person off to one side while flying straight isn't in it.
3. **Only people close enough count.** A box shorter than
   ``detect_person_min_height_frac`` of the frame is far away. Without this, anyone at
   the far end of a long hallway would freeze the drone.
4. **Hold the stop** for ``detect_person_hold_s`` after the last sighting. The detector
   misses the odd frame, and releasing on every miss would stop-start the drone.
"""

from __future__ import annotations

from typing import Iterable, Optional

from .config import CVNodeConfig
from .detection import Detection
from .detection_worker import DetectionResult

PERSON_LABEL = "person"

# Normalized x-ranges of the three zones. Must match compute_zone_edge_densities, which
# splits the frame into equal thirds the same way.
_ZONE_X_RANGES = {
    "left": (0.0, 1.0 / 3.0),
    "center": (1.0 / 3.0, 2.0 / 3.0),
    "right": (2.0 / 3.0, 1.0),
}


def path_zones(chosen_zone: str) -> frozenset[str]:
    """The zones the drone is about to move through, given obstacle avoidance's choice.
    Forward motion always passes through the center; a turn also sweeps its side."""
    if chosen_zone in ("left", "right"):
        return frozenset({"center", chosen_zone})
    return frozenset({"center"})


def person_in_path(detection: Detection, zones: Iterable[str], min_height_frac: float) -> bool:
    if detection.label != PERSON_LABEL:
        return False
    if detection.y_max - detection.y_min < min_height_frac:
        return False
    for zone in zones:
        lo, hi = _ZONE_X_RANGES[zone]
        if detection.x_max > lo and detection.x_min < hi:
            return True
    return False


class PersonGuard:
    def __init__(self, config: CVNodeConfig):
        if PERSON_LABEL not in config.detect_wanted_labels:
            # The guard would never see a person and silently never stop. Fail loudly.
            raise ValueError(
                f"detect_person_stop is on but '{PERSON_LABEL}' is not in detect_labels "
                f"({config.detect_labels!r}); add it, or set J10_CV_DETECT_PERSON_STOP=0"
            )
        self._max_age_s = config.detect_max_result_age_s
        self._min_height_frac = config.detect_person_min_height_frac
        self._hold_s = config.detect_person_hold_s
        self._last_seen = float("-inf")

    def check(self, result: Optional[DetectionResult], now: float, zones: Iterable[str]) -> Optional[str]:
        """Returns why the drone must stop, or ``None`` if the path is clear of people.
        ``now`` is ``time.monotonic()``, the same clock as ``result.monotonic_time``."""
        if result is None or now - result.monotonic_time > self._max_age_s:
            return "person check stale"
        if result.thermal_paused:
            return "person check paused (CPU hot)"
        zones = tuple(zones)
        if any(person_in_path(d, zones, self._min_height_frac) for d in result.detections):
            # When the person was *detected*, not when this tick re-read the result: the
            # loop runs at 8 Hz against results that arrive at ~2 Hz.
            self._last_seen = max(self._last_seen, result.monotonic_time)
        if now - self._last_seen < self._hold_s:
            return "person ahead"
        return None
