"""Runtime configuration for the CV node. Same pattern as ``mavlink_bridge.config``: a
plain dataclass, overridable by ``J10_CV_*`` environment variables, no config-file library.
"""

from __future__ import annotations

import os
from dataclasses import dataclass, fields
from typing import Any


def _bool(v: str) -> bool:
    return v.strip().lower() in ("1", "true", "yes", "on")


@dataclass(frozen=True)
class CVNodeConfig:
    # --- shared-memory adapter (must match the bridge's shm_name to talk to it) ---------
    shm_name: str = "j10_cv_cmd"

    # --- camera -----------------------------------------------------------------------
    # "picamera2" (Pi Camera Module 3, real hardware — see README for the apt/venv setup
    # it needs), "opencv" (USB/dev webcam via cv2.VideoCapture, for bench-testing the
    # vision logic on a laptop before touching the Pi), or "synthetic" (tests only —
    # construct a SyntheticFrameSource directly, this backend name is not auto-creatable).
    camera_backend: str = "picamera2"
    opencv_device_index: int = 0
    # Deliberately low: this is a hardware-scaled capture size (the ISP/driver downsamples
    # for us), not a full-res frame we then shrink — keeps every downstream step cheap on
    # a Pi Zero 2W with no GPU-accelerated OpenCV build.
    frame_width: int = 320
    frame_height: int = 240
    # How the Pi camera is mounted: 180 = upside down, which is how it sits on JN-10
    # (check with ``rpicam-still --rotation 180``). Applied by libcamera in the ISP, so
    # free; only 0 and 180 are possible. Without it, left and right swap in every
    # obstacle direction and the person detector sees people upside down.
    camera_rotation_deg: int = 180

    # --- vision loop rate ---------------------------------------------------------------
    # Deliberately slower than mavlink_bridge's 20 Hz setpoint rate, a two-rate
    # cascade: the slow layer decides *where to go*, the fast layer
    # (the bridge) guarantees the FC always has a fresh, bounded command regardless of
    # how long a vision tick takes. If this node stalls or crashes, the bridge's own
    # staleness failsafe (cv_stale_timeout_s, default 250 ms) takes over — nothing here
    # needs to coordinate with that directly.
    write_rate_hz: float = 8.0

    # --- region of interest (fraction of frame height, top=0.0 .. bottom=1.0) ------------
    # Crops out the ceiling (near the top) and the floor immediately under the drone (near
    # the bottom) before scoring zones, since neither is a useful "is this direction open"
    # signal and both add noise to the edge-density heuristic.
    roi_top_frac: float = 0.30
    roi_bottom_frac: float = 0.90

    # --- edge-density heuristic ---------------------------------------------------------
    blur_ksize: int = 5           # odd; Gaussian blur before Canny, cuts noise sensitivity
    canny_low: int = 60
    canny_high: int = 150
    # A zone's edge-pixel fraction at/above this reads as "close obstacle" rather than
    # "open space". This number is a starting point, not a calibrated constant — it
    # depends on the lens, lighting, and what the drone flies near; tune on the bench
    # against your actual indoor test space before trusting it in the air (see README).
    blocked_density_threshold: float = 0.12
    # Minimum density advantage a side zone needs over center before the node turns
    # instead of going straight — hysteresis against flicker when two zones are close.
    clear_margin: float = 0.02
    # If even the busiest zone is below this, the frame has almost no edges anywhere: a
    # blank wall filling the view, a covered lens, or a frame too dark to see. Edge density
    # can't tell those apart from open space, so the node stops instead of reading them as
    # "clear". Same caveat as blocked_density_threshold: a starting point, tune it on the
    # bench (log the raw densities for a real open hallway and keep this well below them).
    featureless_density_threshold: float = 0.005

    # --- output shaping ------------------------------------------------------------------
    cruise_vx_mps: float = 0.25       # forward speed on a clear center
    turn_vx_scale: float = 0.5        # forward speed multiplier *while* turning toward a side
    turn_yaw_rate_rps: float = 0.4    # yaw rate toward the clearer side zone
    # Exponential-moving-average smoothing applied to the *output* command, not the raw
    # per-frame decision — keeps a single noisy frame from producing a visible jerk.
    # 1.0 = no smoothing, smaller = smoother/slower to react.
    ema_alpha: float = 0.3

    # --- object detection (see detection.py / detection_worker.py) -----------------------
    # Off by default: it needs a model file and a TFLite runtime that the obstacle-
    # avoidance loop doesn't (see README "Human detection"). When on, a missing model or
    # runtime fails startup rather than silently running without detection.
    detect_enabled: bool = False
    # Relative paths are tried against the working directory, then this package's project
    # root (where `j10-fetch-model` puts them by default).
    # SSDLite-MobileDet (`j10-fetch-model`; see fetch_model.py for why). The others, each
    # `j10-fetch-model --model <name>` then both paths (and its detect_score_threshold):
    #   efficientdet_lite0: models/efficientdet_lite0.tflite + models/efficientdet_lite0_labels.txt (0.65)
    #   ssd_mobilenet_v1:   models/detect.tflite + models/labelmap.txt (0.5)
    detect_model_path: str = "models/mobiledet.tflite"
    detect_labels_path: str = "models/mobiledet_labels.txt"
    # Comma-separated class names to report; everything else the model sees is dropped.
    detect_labels: str = "person"
    # MobileDet measured on JN-10's camera (2026-12-06/07, Pi, side by side with Lite0 on
    # the same frames): a person close (0.7-1 m, legs/body) and at ~3 m scored mostly
    # 0.59-0.77; the backpack the old model called a person scored 0.45-0.55; an empty
    # room 0. At 0.58 MobileDet caught 93% of person frames, longest miss ~0.5 s (the 3 s
    # hold covers it). Lite0 at its 0.65 caught 75%, with a 3.5 s miss: longer than the
    # hold, so the brake would have released with someone there. The margin over the
    # backpack is thin (0.03): the evidence snapshots are there to catch what beats it.
    detect_score_threshold: float = 0.58
    # A ceiling, not a target: inference runs on its own thread and never faster than
    # this, so the Pi Zero 2W isn't pinned at 100% CPU just because frames are available.
    # 1 Hz, not 2: inference is most of the Pi's CPU load and heat (~150 ms each on a
    # Zero 2W), and the drone only has to stop for people inside brake_distance_m (1 m).
    # The cost is up to ~1 s more before a person who walks in is seen.
    detect_max_rate_hz: float = 1.0
    # Skip inference while the picture hasn't changed since the last one: the previous
    # result still describes it, so it's re-issued as fresh instead (see
    # detection_worker.py "Skipping unchanged frames"). Hovering in a still room, the
    # detector then hardly runs; moving, the picture always changes and it runs at
    # detect_max_rate_hz as before. Off = run inference at every opportunity.
    detect_skip_unchanged: bool = True
    # "Changed": more than detect_change_frac of a small grayscale copy of the frame
    # differs by more than detect_change_pixel_delta (0-255) from the frame the detector
    # last ran on. A person 5 m away covers ~4% of the frame, 3 m ~11%; camera noise and
    # auto-exposure flicker stay well under both. Set low on purpose: a false "changed"
    # only costs one inference, a false "unchanged" re-issues an old answer.
    detect_change_frac: float = 0.01
    detect_change_pixel_delta: int = 20
    # Run the detector at least this often even when nothing changed, so a person it
    # missed in one frame isn't missed for as long as the room stays still.
    detect_recheck_s: float = 3.0
    # Of the Zero 2W's 4 cores — leaves the vision loop and mavlink_bridge their own.
    detect_threads: int = 2
    # Detection pauses at/above the first and resumes at/below the second (hysteresis).
    # The Zero 2W throttles itself at 80 C; obstacle avoidance keeps running throughout.
    detect_temp_pause_c: float = 75.0
    detect_temp_resume_c: float = 68.0
    # Latest result as JSON, rewritten atomically after every inference. "" disables it.
    detect_status_path: str = "/dev/shm/j10_detections.json"
    # Annotated JPEGs of frames with a detection in them. "" disables it.
    detect_snapshot_dir: str = ""
    detect_snapshot_min_interval_s: float = 2.0
    detect_snapshot_max_files: int = 200

    # --- person stop (see person_guard.py) ------------------------------------------------
    # With detection on, a person in the drone's path stops it. On by default whenever
    # detection is: a detector that sees someone ahead and lets the drone fly on is worse
    # than none.
    detect_person_stop: bool = True
    # A person box shorter than this fraction of the frame height is treated as far away
    # and ignored. With the standard Camera Module 3 (~41 deg vertical view) a 1.7 m
    # standing person fills 0.3 of the frame at roughly 7.5 m, a seated one at roughly 5.5 m.
    detect_person_min_height_frac: float = 0.3
    # Confirm a person before braking for them: a person box only counts once the next
    # inference, on a newer frame, sees a person in about the same place (boxes overlap by
    # at least detect_confirm_min_overlap, within detect_confirm_window_s). A first sighting
    # makes the detector look again straight away instead of waiting for the 1 Hz ceiling,
    # so a real person costs one extra inference (a few hundred ms), and a one-frame false
    # "person" (a coat, a shadow) never brakes. Off = brake on the first sighting (as before).
    detect_person_confirm: bool = True
    detect_confirm_window_s: float = 2.0
    # Loose on purpose: someone walking moves between two frames.
    detect_confirm_min_overlap: float = 0.1
    # Stay stopped this long after the last sighting: the detector misses the odd frame.
    # 3 s at the 1 Hz detection rate: a single missed inference never releases the brake.
    detect_person_hold_s: float = 3.0
    # Older than this, the latest result can't vouch for the path and the drone stops.
    # Two inference periods at the 1 Hz ceiling: one for the normal gap between results,
    # one for a slow inference or a dropped frame. A re-issued result (picture unchanged)
    # counts as fresh, so this only bites when the picture changes and the detector
    # falls behind.
    detect_max_result_age_s: float = 2.0

    # --- braking while the pilot flies by RC (see proximity.py) ---------------------------
    # Writes what the camera sees ahead as distances to a second shared-memory segment;
    # the bridge forwards them to PX4, whose Collision Prevention brakes the pilot's
    # stick input in Position mode. Needs the FC set up for it: docs/fc_setup.md.
    rc_brake_enabled: bool = True
    obstacle_shm_name: str = "j10_cv_obstacles"
    # The camera's field of view as cv_node captures it. Camera Module 3 (standard lens)
    # sees 66 x 41 deg at 16:9; the 4:3 frame cv_node asks for keeps the full height and
    # crops the sides, leaving about 53 deg across. Check it on the real camera (README).
    camera_hfov_deg: float = 53.0
    camera_vfov_deg: float = 41.0
    # Width of one direction "bin". Narrower is more precise, but a person's box has to
    # cover a bin to register.
    proximity_bin_deg: float = 4.0
    # Nothing is reported beyond this: a person estimated farther away is "clear".
    proximity_max_m: float = 10.0
    # Where "can't see" / "blocked" / "person check unavailable" are reported. Must equal
    # 0.1 m under the FC's CP_DIST (1.1): an obstacle just inside CP_DIST holds the
    # drone where it is (docs/fc_setup.md). Was 1.5 / CP_DIST 1.6; the drone now only
    # has to stop 1 m from people. The person distance estimate is about +-0.3-0.4 m,
    # so it can stop as close as ~0.6-0.7 m from someone.
    brake_distance_m: float = 1.0
    # Person size for estimating distance from a box (see proximity.py). Someone shorter
    # than this (seated, a child) reads as farther than they are, so the drone brakes
    # later for them: lower person_height_m if that matters more than early braking.
    person_height_m: float = 1.7
    person_width_m: float = 0.45

    # --- camera watchdog --------------------------------------------------------------------
    # The Pi camera can hang ("Camera frontend has timed out", e.g. a loose ribbon): the
    # capture call then never returns and the whole node freezes. With no new frame for
    # this long, the node logs it and exits (code 3) so whatever runs it can restart it
    # (tools/pi/local_stream.sh does). Meanwhile the bridge already brakes on "camera data
    # stale" (0.4 s). 0 = off.
    camera_stall_timeout_s: float = 5.0

    # --- live view (bench testing only) --------------------------------------------------
    # The camera belongs to this node, so a person watching can't open it separately. Set a
    # path (e.g. /dev/shm/j10_view.jpg) and the node writes a small JPEG there of what it
    # sees: people boxes, the brake state and distance. tools/pi/view_server.py streams it
    # to a browser. "" = off (the default): nothing is drawn or written.
    debug_view_path: str = ""
    # Kept low: on the drone's WiFi the view shares the air with the MAVLink link.
    debug_view_rate_hz: float = 2.0
    # Live video from the same camera (Pi camera only): a port, e.g. 8554, turns it on;
    # 0 = off (the default). Watch with
    #   ffplay -fflags nobuffer -flags low_delay -framedrop -f h264 tcp://<Pi>:8554
    # Encoded by the Pi's hardware H.264 encoder, so it costs little CPU, but it does use
    # the WiFi the bridge uses: keep the bitrate low on the drone's PW-Link. Same aspect
    # ratio as frame_width x frame_height (4:3). Bench only: stop it before flying.
    video_stream_port: int = 0
    video_stream_width: int = 640
    video_stream_height: int = 480
    video_stream_bitrate: int = 600_000
    video_stream_fps: int = 15
    # "baseline": what browsers' WebRTC players (SHM's live view) decode everywhere.
    video_stream_profile: str = "baseline"

    log_level: str = "INFO"

    @classmethod
    def from_env(cls, prefix: str = "J10_CV_") -> "CVNodeConfig":
        kwargs: dict[str, Any] = {}
        for f in fields(cls):
            raw = os.environ.get(prefix + f.name.upper())
            if raw is None:
                continue
            if f.type in (int, "int"):
                kwargs[f.name] = int(raw)
            elif f.type in (float, "float"):
                kwargs[f.name] = float(raw)
            elif f.type in (bool, "bool"):
                kwargs[f.name] = _bool(raw)
            else:
                kwargs[f.name] = raw
        return cls(**kwargs)

    @property
    def write_period_s(self) -> float:
        return 1.0 / self.write_rate_hz

    @property
    def detect_wanted_labels(self) -> frozenset[str]:
        return frozenset(s.strip() for s in self.detect_labels.split(",") if s.strip())
