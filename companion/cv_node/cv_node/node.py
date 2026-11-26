"""CVNode: wires camera -> obstacle_avoidance -> smoothing -> j10_shm_protocol together.

Mirrors ``mavlink_bridge.bridge.MavlinkBridge`` on purpose: same dependency-injectable
constructor (a real default, override for tests), same fixed-rate loop with drift
correction, same "a tick that fails doesn't crash the process" posture, same
signal-driven ``stop()``.
"""

from __future__ import annotations

import logging
import time
from typing import Optional

import cv2
from j10_shm_protocol import CVCommandWriter

from .camera import FrameSource, create_frame_source
from .config import CVNodeConfig
from .detection import create_detector
from .detection_output import DetectionPublisher
from .detection_worker import DetectionWorker
from .obstacle_avoidance import compute_zone_edge_densities, decide
from .smoothing import EmaSmoother

log = logging.getLogger("j10.cv_node")


class CVNode:
    def __init__(
        self,
        config: CVNodeConfig,
        frame_source: Optional[FrameSource] = None,
        writer: Optional[CVCommandWriter] = None,
        detection_worker: Optional[DetectionWorker] = None,
    ):
        self.config = config
        # Built first: with detection enabled, a missing model or runtime should fail
        # startup before the camera is opened or the shared-memory segment is created.
        if detection_worker is None and config.detect_enabled:
            detection_worker = DetectionWorker(
                create_detector(config), config, sink=DetectionPublisher(config)
            )
        self.detection_worker = detection_worker
        self.frame_source = frame_source or create_frame_source(config)
        self.writer = writer or CVCommandWriter(name=config.shm_name)
        self._vx_smoother = EmaSmoother(config.ema_alpha)
        self._yaw_smoother = EmaSmoother(config.ema_alpha)
        self._stop = False
        if self.detection_worker is not None:
            self.detection_worker.start()

    def stop(self) -> None:
        self._stop = True

    def run(self, max_iterations: Optional[int] = None) -> None:
        """Blocks, running the vision loop until ``stop()`` is called. ``max_iterations``
        is for tests/dry-runs only — the real entrypoint never sets it, and relies on a
        signal handler calling ``stop()`` instead (see ``__main__.py``). When set, this
        also skips the inter-tick sleep so a test doesn't pay for real wall-clock time."""
        period = self.config.write_period_s
        next_tick = time.monotonic()
        overrun_warned_at = 0.0
        iterations = 0

        while not self._stop:
            self._tick()
            iterations += 1
            if max_iterations is not None and iterations >= max_iterations:
                break

            next_tick += period
            sleep_for = next_tick - time.monotonic()
            if sleep_for > 0:
                time.sleep(sleep_for)
            else:
                now = time.monotonic()
                if now - overrun_warned_at > 1.0:
                    log.warning("vision loop overrun by %.1f ms", -sleep_for * 1000)
                    overrun_warned_at = now
                next_tick = now

    def _tick(self) -> None:
        frame = self.frame_source.read()
        if frame is None:
            log.warning("camera read failed; skipping this tick (bridge will fail safe on staleness)")
            return

        # Hand the frame over and move on — detection runs on its own thread at its own
        # (much slower) rate and must never hold up the command this tick has to write.
        if self.detection_worker is not None:
            self.detection_worker.submit(frame)

        try:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
            densities = compute_zone_edge_densities(gray, self.config)
            decision = decide(densities, self.config)
        except Exception:
            log.exception("vision pipeline error; skipping this tick")
            return

        if decision.blocked:
            # Smoothing is for maneuvering, not for stopping: a stop lands on this command,
            # and the smoothers restart from zero so the next move ramps up from the stop.
            vx = self._vx_smoother.hold(0.0)
            yaw_rate = self._yaw_smoother.hold(0.0)
        else:
            vx = self._vx_smoother.update(decision.vx)
            yaw_rate = self._yaw_smoother.update(decision.yaw_rate)
        self.writer.write(vx=vx, vy=decision.vy, vz=decision.vz, yaw_rate=yaw_rate, valid=True)

        log.debug(
            "zone=%s blocked=%s densities=%s -> vx=%.2f yaw_rate=%.2f",
            decision.chosen_zone, decision.blocked, decision.densities.as_dict(),
            vx, yaw_rate,
        )

    def close(self) -> None:
        """Best-effort: mark the last command explicitly invalid before closing, so the
        bridge doesn't have to wait out the full staleness timeout to notice a clean
        shutdown. Mirrors MavlinkBridge._shutdown_settle()'s reasoning in the other
        direction — this is the writer side telling the reader "I'm done", not the
        reader assuming silence means failure."""
        try:
            self.writer.write(0.0, 0.0, 0.0, 0.0, valid=False)
        except Exception:
            log.exception("failed to write shutdown marker")
        if self.detection_worker is not None:
            self.detection_worker.stop()
        self.frame_source.close()
        self.writer.close()
