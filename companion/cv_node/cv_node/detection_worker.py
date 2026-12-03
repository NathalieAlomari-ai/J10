"""DetectionWorker: runs the detector on its own thread, off the vision loop's clock.

Inference on a Pi Zero 2W takes several hundred milliseconds — longer than the whole
125 ms vision tick, and longer than ``mavlink_bridge``'s 250 ms staleness timeout. Run
inline, every inference would trip the bridge's failsafe hover. So the vision loop only
*hands over* its newest frame (``submit``, never blocks) and carries on; this thread
picks up whichever frame is newest when it's next free. Frames in between are dropped on
purpose — a detection of where a person was 600 ms ago is worth less than one of where
they are now.

Two things keep the Pi from cooking itself: a rate ceiling (``detect_max_rate_hz``) so the
thread idles between inferences instead of running back-to-back, and a thermal gate that
skips inference entirely while the SoC is too hot.

Skipping unchanged frames
-------------------------
Inference is most of the Pi's CPU load. While the picture stays the same (hovering in a
still room, sitting on the bench) running it again would only repeat the last answer.
So, with ``detect_skip_unchanged``, each frame is first compared with the frame the
detector last *ran on*: a small grayscale copy, pixel by pixel. If almost nothing moved,
the last answer is re-issued as a fresh result (``reused=True``) without inference;
otherwise the detector runs (still never faster than ``detect_max_rate_hz``).

Why that's safe:

- The comparison is always against the frame the detector actually ran on, never against
  the previous frame, so slow changes (someone edging in) add up until they count.
- A re-issued answer is the detector's own answer about this same picture: a person it
  saw is still reported, and keeps the brake on.
- At most ``detect_recheck_s`` passes between real inferences, so a person the detector
  missed in one frame isn't missed for as long as the room stays still.
- A thermal pause forgets the last answer, so nothing is re-issued across a pause.
- When the picture changes and the detector hasn't caught up yet, nothing is re-issued:
  the last result just ages, and ``detect_max_result_age_s`` stops the drone if it gets
  too old, exactly as without skipping.
"""

from __future__ import annotations

import dataclasses
import logging
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Optional, Protocol

import cv2
import numpy as np

from .config import CVNodeConfig
from .detection import Detection, Detector

log = logging.getLogger("j10.cv_node.detection")

_THERMAL_ZONE = "/sys/class/thermal/thermal_zone0/temp"

# Size of the grayscale copy used to tell whether the picture changed. Small on purpose:
# INTER_AREA averages blocks of pixels, which smooths sensor noise, and the compare costs
# well under a millisecond. Still 3000 pixels, so 1% is 30 of them.
_CHANGE_SIZE = (64, 48)  # (width, height), as cv2.resize wants it

# Between re-issued results the worker looks at the newest frame this often. Cheap, and
# it bounds how long a change can go unnoticed (the inference itself may then still
# wait for the rate ceiling).
_REUSE_PERIOD_S = 0.25


def small_gray(frame: "np.ndarray") -> "np.ndarray":
    """The frame as a small grayscale image, for comparing two frames cheaply."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    return cv2.resize(gray, _CHANGE_SIZE, interpolation=cv2.INTER_AREA)


def changed_fraction(a: "np.ndarray", b: "np.ndarray", pixel_delta: int) -> float:
    """Fraction of pixels that differ by more than ``pixel_delta`` (0-255)."""
    return float(np.count_nonzero(cv2.absdiff(a, b) > pixel_delta)) / a.size


def read_cpu_temp_c(path: str = _THERMAL_ZONE) -> Optional[float]:
    """SoC temperature in Celsius, or ``None`` where there's no such sensor (a dev
    machine) — callers treat ``None`` as "can't tell, don't gate on it"."""
    try:
        with open(path, encoding="ascii") as f:
            return int(f.read().strip()) / 1000.0
    except (OSError, ValueError):
        return None


@dataclass(frozen=True)
class DetectionResult:
    wall_time: float                      # time.time() when the result was produced
    detections: tuple[Detection, ...]
    inference_ms: float                   # 0.0 when thermal_paused
    cpu_temp_c: Optional[float]
    thermal_paused: bool
    # time.monotonic() when produced. Freshness checks use this, not wall_time: a Pi with
    # no RTC can jump its wall clock by months when NTP syncs mid-session. The 0.0 default
    # reads as infinitely old, so a result built without it never passes as fresh.
    monotonic_time: float = 0.0
    # True: no inference ran; the picture hadn't changed since the last one, so its
    # detections are re-issued with a new time (see "Skipping unchanged frames").
    reused: bool = False

    def as_dict(self) -> dict[str, Any]:
        return {
            "time": round(self.wall_time, 3),
            "detections": [d.as_dict() for d in self.detections],
            "inference_ms": round(self.inference_ms, 1),
            "cpu_temp_c": self.cpu_temp_c,
            "thermal_paused": self.thermal_paused,
            "reused": self.reused,
        }


class DetectionSink(Protocol):
    def publish(self, result: DetectionResult, frame: "np.ndarray") -> None: ...


class DetectionWorker:
    def __init__(
        self,
        detector: Detector,
        config: CVNodeConfig,
        sink: Optional[DetectionSink] = None,
        read_temp_c: Callable[[], Optional[float]] = read_cpu_temp_c,
    ):
        self.config = config
        self._detector = detector
        self._sink = sink
        self._read_temp_c = read_temp_c
        self._thermal_paused = False
        # The last result that came from a real inference, and a small grayscale copy of
        # the frame it ran on. None: nothing that may be re-issued.
        self._inferred: Optional[DetectionResult] = None
        self._inferred_small: Optional["np.ndarray"] = None

        self._lock = threading.Lock()
        self._pending: Optional["np.ndarray"] = None
        self._latest: Optional[DetectionResult] = None
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._loop, name="j10-detect", daemon=True)
        self._thread.start()

    def submit(self, frame: "np.ndarray") -> None:
        """Offer a frame. Never blocks; replaces any frame still waiting."""
        with self._lock:
            self._pending = frame
        self._wake.set()

    def latest(self) -> Optional[DetectionResult]:
        with self._lock:
            return self._latest

    def stop(self) -> None:
        self._stop.set()
        self._wake.set()
        if self._thread is not None:
            self._thread.join(timeout=5.0)
        self._detector.close()

    def process(self, frame: "np.ndarray", allow_skip: bool = False) -> DetectionResult:
        """One synchronous detection pass: thermal gate, inference, publish. The thread
        loop calls this with ``allow_skip`` (re-issue the last answer if the picture
        hasn't changed); tests and the ``j10-detect`` CLI call it directly, where every
        call runs the detector."""
        temp = self._read_temp_c()
        self._update_thermal_gate(temp)

        if self._thermal_paused:
            # Forget the last answer: after a pause, only a new inference may vouch.
            self._inferred = self._inferred_small = None
            result = DetectionResult(time.time(), (), 0.0, temp, thermal_paused=True,
                                     monotonic_time=time.monotonic())
        else:
            small = small_gray(frame) if self.config.detect_skip_unchanged else None
            if allow_skip and small is not None and self._unchanged(small, time.monotonic()):
                assert self._inferred is not None
                result = dataclasses.replace(
                    self._inferred, wall_time=time.time(), monotonic_time=time.monotonic(),
                    inference_ms=0.0, cpu_temp_c=temp, reused=True)
            else:
                started = time.perf_counter()
                detections = self._detector.detect(frame)
                inference_ms = (time.perf_counter() - started) * 1000.0
                result = DetectionResult(time.time(), tuple(detections), inference_ms, temp, thermal_paused=False,
                                         monotonic_time=time.monotonic())
                self._inferred, self._inferred_small = result, small

        with self._lock:
            self._latest = result
        if self._sink is not None:
            try:
                self._sink.publish(result, frame)
            except Exception:
                log.exception("detection sink failed; result still available via latest()")
        return result

    def _unchanged(self, small: "np.ndarray", now: float) -> bool:
        """Whether the last inference's answer still describes this picture."""
        if self._inferred is None or self._inferred_small is None:
            return False
        if now - self._inferred.monotonic_time >= self.config.detect_recheck_s:
            return False
        if small.shape != self._inferred_small.shape:
            return False
        frac = changed_fraction(small, self._inferred_small, self.config.detect_change_pixel_delta)
        return frac <= self.config.detect_change_frac

    def _update_thermal_gate(self, temp: Optional[float]) -> None:
        if temp is None:
            return
        if not self._thermal_paused and temp >= self.config.detect_temp_pause_c:
            self._thermal_paused = True
            log.warning("CPU at %.1f C; pausing detection until it cools to %.1f C",
                        temp, self.config.detect_temp_resume_c)
        elif self._thermal_paused and temp <= self.config.detect_temp_resume_c:
            self._thermal_paused = False
            log.info("CPU back down to %.1f C; resuming detection", temp)

    def _loop(self) -> None:
        min_period = 1.0 / self.config.detect_max_rate_hz
        while not self._stop.is_set():
            if not self._wake.wait(timeout=0.5):
                continue
            self._wake.clear()
            with self._lock:
                frame, self._pending = self._pending, None
            if frame is None:
                continue

            started = time.monotonic()
            reused = False
            try:
                reused = self.process(frame, allow_skip=True).reused
            except Exception:
                log.exception("detection failed on this frame; continuing")
            # After an inference, wait out the rate ceiling. After a re-issued answer,
            # look again soon: no inference ran, and the last real one was at least a
            # full period ago (a re-issue only ever follows that wait), so the next one
            # may run as soon as the picture changes.
            period = min(_REUSE_PERIOD_S, min_period) if reused else min_period
            remaining = period - (time.monotonic() - started)
            if remaining > 0:
                self._stop.wait(remaining)
