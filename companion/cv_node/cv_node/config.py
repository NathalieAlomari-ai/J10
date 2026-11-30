"""Runtime configuration for the CV node. Same pattern as ``mavlink_bridge.config``: a
plain dataclass, overridable by ``J10_CV_*`` environment variables, no config-file library.
"""

from __future__ import annotations

import os
from dataclasses import dataclass, field, fields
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
    detect_model_path: str = "models/detect.tflite"
    detect_labels_path: str = "models/labelmap.txt"
    # Comma-separated class names to report; everything else the model sees is dropped.
    detect_labels: str = "person"
    detect_score_threshold: float = 0.5
    # A ceiling, not a target: inference runs on its own thread and never faster than
    # this, so the Pi Zero 2W isn't pinned at 100% CPU just because frames are available.
    detect_max_rate_hz: float = 2.0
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
    # Stay stopped this long after the last sighting: the detector misses the odd frame.
    detect_person_hold_s: float = 2.0
    # Older than this, the latest result can't vouch for the path and the drone stops.
    # Several inference periods of slack at the 2 Hz ceiling.
    detect_max_result_age_s: float = 1.5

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
    # 0.1 m under the FC's CP_DIST (1.6): an obstacle just inside CP_DIST holds the
    # drone where it is (docs/fc_setup.md).
    brake_distance_m: float = 1.5
    # Person size for estimating distance from a box (see proximity.py). Someone shorter
    # than this (seated, a child) reads as farther than they are, so the drone brakes
    # later for them: lower person_height_m if that matters more than early braking.
    person_height_m: float = 1.7
    person_width_m: float = 0.45

    # --- live video to the SHM dashboard (see stream.py) ---------------------------------
    # The media server, e.g. rtmp://<UAT server>:1935: the same mediamtx the DJI drones
    # push to. Empty = no stream. Kept out of git: set it in ~/jn10-stream.env (run.sh
    # reads it), see TESTING.md.
    stream_url: str = ""
    # The stream's name on the server: the last part of the address, like a DJI drone's
    # serial. Must not clash with any other drone's. Empty = jn10-<this Pi's serial>.
    stream_name: str = ""
    # The server's publish login, if it has one. Never logged (repr=False).
    stream_user: str = field(default="", repr=False)
    stream_pass: str = field(default="", repr=False)
    # 4:3 like the 320x240 frames the CV uses, so both come from the same crop of the
    # sensor and the camera's field of view (camera_hfov_deg) stays the same.
    stream_width: int = 960
    stream_height: int = 720
    stream_fps: int = 25
    stream_bitrate_kbps: int = 2000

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
