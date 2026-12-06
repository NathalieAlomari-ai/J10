"""CVNode: wires camera -> obstacle_avoidance -> smoothing -> j10_shm_protocol together.

Mirrors ``mavlink_bridge.bridge.MavlinkBridge`` on purpose: same dependency-injectable
constructor (a real default, override for tests), same fixed-rate loop with drift
correction, same "a tick that fails doesn't crash the process" posture, same
signal-driven ``stop()``.
"""

from __future__ import annotations

import logging
import os
import threading
import time
from pathlib import Path
from typing import Optional

import cv2
from j10_shm_protocol import REASON_TEXT, CVCommandWriter, ObstacleScanWriter

from .camera import FrameSource, create_frame_source
from .config import CVNodeConfig
from .detection import create_detector
from .detection_output import DetectionPublisher, annotate
from .detection_worker import DetectionWorker
from .obstacle_avoidance import compute_zone_edge_densities, decide
from .person_guard import PersonGuard, path_zones
from .proximity import ProximityBuilder
from .smoothing import EmaSmoother

log = logging.getLogger("j10.cv_node")


class CVNode:
    def __init__(
        self,
        config: CVNodeConfig,
        frame_source: Optional[FrameSource] = None,
        writer: Optional[CVCommandWriter] = None,
        detection_worker: Optional[DetectionWorker] = None,
        obstacle_writer: Optional[ObstacleScanWriter] = None,
    ):
        self.config = config
        # Built first: with detection enabled, a missing model or runtime should fail
        # startup before the camera is opened or the shared-memory segment is created.
        if detection_worker is None and config.detect_enabled:
            detection_worker = DetectionWorker(
                create_detector(config), config, sink=DetectionPublisher(config)
            )
        self.detection_worker = detection_worker
        # Also before the camera: a person stop that can never fire (no "person" in
        # detect_labels) is a startup error, not a silent no-op.
        self.person_guard = (
            PersonGuard(config) if detection_worker is not None and config.detect_person_stop else None
        )
        self._last_stop_reason: Optional[str] = None
        self.frame_source = frame_source or create_frame_source(config)
        self.writer = writer or CVCommandWriter(name=config.shm_name)
        # Braking under RC: what's ahead, as distances, for the bridge to hand PX4.
        self.proximity = ProximityBuilder(config) if config.rc_brake_enabled else None
        self.obstacle_writer = (
            (obstacle_writer or ObstacleScanWriter(name=config.obstacle_shm_name))
            if self.proximity is not None else None
        )
        self._last_brake_reason: Optional[int] = None
        self._vx_smoother = EmaSmoother(config.ema_alpha)
        self._yaw_smoother = EmaSmoother(config.ema_alpha)
        self._view_path = Path(config.debug_view_path) if config.debug_view_path else None
        self._view_due = 0.0
        self._view_failed = False
        self._stop = False
        self._last_frame_at = time.monotonic()  # watchdog: last frame the camera delivered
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
        self._last_frame_at = time.monotonic()
        if self.config.camera_stall_timeout_s > 0 and max_iterations is None:
            threading.Thread(target=self._watch_camera, name="j10-camera-watchdog", daemon=True).start()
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

    def _watch_camera(self, exit_fn=os._exit) -> None:
        """Exits the process when the camera stops delivering frames (see
        ``camera_stall_timeout_s``). ``os._exit``, not an exception: the main thread is
        stuck inside the camera call and would never see one."""
        timeout = self.config.camera_stall_timeout_s
        while not self._stop:
            stalled = time.monotonic() - self._last_frame_at
            if stalled > timeout:
                log.error("camera delivered no frame for %.1f s (hung?); exiting so it can be "
                          "restarted", stalled)
                exit_fn(3)
                return
            time.sleep(min(0.5, timeout / 4))

    def _tick(self) -> None:
        frame = self.frame_source.read()
        if frame is None:
            log.warning("camera read failed; skipping this tick (bridge will fail safe on staleness)")
            return
        self._last_frame_at = time.monotonic()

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

        now = time.monotonic()
        detection = self.detection_worker.latest() if self.person_guard is not None else None
        scan = None
        if self.proximity is not None:
            try:
                scan = self._write_obstacles(decision, now, detection)
            except Exception:
                # Don't let it cost this tick's velocity command too. The scan going stale
                # makes the bridge report "can't see" to the FC.
                log.exception("obstacle scan error; skipping it this tick")

        stop_reason: Optional[str] = None
        if decision.blocked:
            stop_reason = f"obstacle avoidance: {decision.chosen_zone}"
        elif self.person_guard is not None:
            stop_reason = self.person_guard.check(detection, now, path_zones(decision.chosen_zone))

        if stop_reason is not None:
            # Smoothing is for maneuvering, not for stopping: a stop lands on this command,
            # and the smoothers restart from zero so the next move ramps up from the stop.
            vx = self._vx_smoother.hold(0.0)
            yaw_rate = self._yaw_smoother.hold(0.0)
            vy = vz = 0.0
        else:
            vx = self._vx_smoother.update(decision.vx)
            yaw_rate = self._yaw_smoother.update(decision.yaw_rate)
            vy, vz = decision.vy, decision.vz
        self.writer.write(vx=vx, vy=vy, vz=vz, yaw_rate=yaw_rate, valid=True)

        if self._view_path is not None and now >= self._view_due:
            self._view_due = now + 1.0 / self.config.debug_view_rate_hz
            try:
                self._write_view(frame, detection, scan)
            except Exception:
                # A bench aid: it must never cost the command or the brake. Say so once.
                if not self._view_failed:
                    log.exception("live view failed; carrying on without it")
                    self._view_failed = True

        if stop_reason != self._last_stop_reason:
            # Once per change, not per tick: a stop held for 2 s would otherwise be 16 lines.
            if stop_reason is not None:
                log.warning("stopping: %s", stop_reason)
            else:
                log.info("path clear, moving again")
            self._last_stop_reason = stop_reason

        log.debug(
            "zone=%s blocked=%s densities=%s stop=%s -> vx=%.2f yaw_rate=%.2f",
            decision.chosen_zone, decision.blocked, decision.densities.as_dict(),
            stop_reason, vx, yaw_rate,
        )

    def _write_view(self, frame, detection, scan) -> None:
        """The live view: the frame, people boxes, and what the FC is being told."""
        img = annotate(frame, detection.detections if detection is not None else (),
                       detection.unconfirmed if detection is not None else ())
        w = img.shape[1]
        if scan is None:
            text, color = "no obstacle scan", (0, 165, 255)
        elif scan.reason:
            text, color = f"BRAKE: {REASON_TEXT[scan.reason]} {scan.nearest_m:.1f} m", (0, 0, 255)
        else:
            text, color = "clear", (0, 200, 0)
        cv2.rectangle(img, (0, 0), (w, 34), (0, 0, 0), -1)
        cv2.putText(img, text, (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)
        if detection is not None:
            how = "reused (picture unchanged)" if detection.reused else f"detector ran: {detection.inference_ms:.0f} ms"
            cv2.putText(img, how, (4, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (200, 200, 200), 1, cv2.LINE_AA)
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if not ok:
            raise RuntimeError("JPEG encoding failed")
        # Write-then-rename: the view server never reads half a picture.
        tmp = self._view_path.with_suffix(".tmp")
        tmp.write_bytes(jpg.tobytes())
        os.replace(tmp, self._view_path)

    def _write_obstacles(self, decision, now: float, detection):
        scan = self.proximity.build(decision, now, person_check=self.person_guard is not None,
                                    detection=detection)
        self.obstacle_writer.write(scan.angle_offset_deg, scan.increment_deg, scan.min_distance_cm,
                                   scan.max_distance_cm, scan.distances_cm, scan.reason)
        if scan.reason != self._last_brake_reason:
            if scan.reason:
                log.warning("RC brake: %s at %.1f m", REASON_TEXT[scan.reason], scan.nearest_m)
            elif self._last_brake_reason is not None:
                log.info("RC brake: path clear")
            self._last_brake_reason = scan.reason
        return scan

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
        if self.obstacle_writer is not None:
            # No "invalid" marker here: the bridge treats a scan that stops updating as
            # "can't see" within obstacle_stale_timeout_s, which is the right answer.
            self.obstacle_writer.close()
