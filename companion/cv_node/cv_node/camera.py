"""Frame sources. One tiny interface, three implementations — real Pi Camera Module 3,
a USB/dev webcam for bench-testing the vision logic on a laptop, and a synthetic source
for tests that needs neither a camera nor a camera library installed.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Iterator, Optional, Protocol, Sequence

import cv2
import numpy as np

from .config import CVNodeConfig


class FrameSource(Protocol):
    def read(self) -> Optional["np.ndarray"]:
        """Returns the next frame — BGR (HxWx3), OpenCV's channel order — or ``None`` on
        a capture failure. The node makes its own grayscale copy for obstacle avoidance;
        the detector needs the color. ``None`` is
        not an exception: the node treats it as "skip this tick" and moves on — a camera
        hiccup should not crash the process, and not writing is exactly what lets the
        bridge's own staleness failsafe take over if it keeps happening."""
        ...

    def close(self) -> None: ...


class PiCamera2Source:
    """The real thing: Raspberry Pi Camera Module 3 via ``picamera2``/``libcamera``.

    ``picamera2`` is imported lazily, inside ``__init__``, not at module load time — it's
    a system package on Raspberry Pi OS (``apt install python3-picamera2``, not pip; see
    ``../README.md``) and simply isn't importable on a dev machine or in CI. Keeping the
    import local means this module — and everything that imports it — stays importable
    everywhere else; only actually *constructing* this class requires the real hardware.
    """

    def __init__(self, width: int, height: int, autofocus: bool = False,
                 rotation_deg: Optional[int] = None, stream=None):
        """``stream``: a ``VideoStreamSettings`` to also send live video to a viewer
        (see video_stream.py), or ``None`` (the default) for vision only."""
        from libcamera import Transform  # noqa: PLC0415 — ships with picamera2
        from picamera2 import Picamera2  # noqa: PLC0415 — see class docstring

        rotation = camera_rotation() if rotation_deg is None else rotation_deg
        if rotation not in (0, 180):
            raise ValueError(f"camera rotation must be 0 or 180, not {rotation}")
        flip = 1 if rotation == 180 else 0
        self._picam2 = Picamera2()
        self._stream_server = None
        if stream is None:
            video_config = self._picam2.create_video_configuration(
                main={"size": (width, height), "format": "RGB888"},
                transform=Transform(hflip=flip, vflip=flip),
            )
            self._picam2.configure(video_config)
            self._picam2.start()
        else:
            self._start_with_stream(width, height, Transform(hflip=flip, vflip=flip), stream)
        if autofocus:
            # Camera Module 3 only. Its lens otherwise sits at a fixed focus, and a label
            # 30 cm away comes out too soft to decode. Off for navigation, where refocusing
            # would only add lag and the edges it needs don't have to be sharp.
            from libcamera import controls  # noqa: PLC0415 — ships with picamera2

            self._picam2.set_controls({"AfMode": controls.AfModeEnum.Continuous})

    def _start_with_stream(self, width: int, height: int, transform, stream) -> None:
        """One camera, two outputs of the same picture: the larger ``main`` goes to the
        Pi's hardware H.264 encoder for the viewer, the small ``lores`` to vision. The
        Pi Zero's ISP only gives ``lores`` as YUV420, so ``read`` converts it to BGR
        (about a millisecond at 320x240). Same aspect ratio for both, so vision's field of
        view (camera_hfov_deg) doesn't change when streaming is turned on."""
        from picamera2.encoders import H264Encoder  # noqa: PLC0415 — see class docstring
        from picamera2.outputs import FileOutput  # noqa: PLC0415

        from .video_stream import EncoderSink, H264StreamServer  # noqa: PLC0415

        if stream.width * height != stream.height * width:
            raise ValueError(f"stream {stream.width}x{stream.height} must have the same aspect "
                             f"ratio as the vision frame {width}x{height}")
        video_config = self._picam2.create_video_configuration(
            main={"size": (stream.width, stream.height), "format": "YUV420"},
            lores={"size": (width, height), "format": "YUV420"},
            transform=transform,
            controls={"FrameRate": stream.fps},
        )
        self._picam2.configure(video_config)
        self._stream_server = H264StreamServer(stream.port)
        try:
            encoder = H264Encoder(bitrate=stream.bitrate, repeat=True, iperiod=stream.fps,
                                  profile=stream.profile or None)
            self._picam2.start_recording(encoder, FileOutput(EncoderSink(self._stream_server)))
        except Exception:
            self._stream_server.close()  # don't leave the port held by a failed start
            self._stream_server = None
            raise

    def read(self) -> Optional["np.ndarray"]:
        if self._stream_server is not None:
            yuv = self._picam2.capture_array("lores")
            return cv2.cvtColor(yuv, cv2.COLOR_YUV2BGR_I420)
        # libcamera names formats by packed-word order, so "RGB888" arrives in memory
        # as B, G, R — already the BGR every FrameSource returns. No conversion needed.
        return self._picam2.capture_array()

    def close(self) -> None:
        if self._stream_server is not None:
            self._picam2.stop_recording()
            self._stream_server.close()
        else:
            self._picam2.stop()


class OpenCVCameraSource:
    """A USB or `/dev/videoN` webcam via ``cv2.VideoCapture``. Not what flies on the
    drone — this exists so the obstacle-avoidance logic can be exercised against a real,
    moving scene on a laptop before it ever touches the Pi Camera Module 3."""

    # How long read() waits for a newer frame before reporting a failed read.
    _READ_TIMEOUT_S = 1.0

    def __init__(self, index: int, width: int, height: int):
        self._cap = cv2.VideoCapture(index)
        if not self._cap.isOpened():
            raise RuntimeError(f"could not open camera device index {index}")
        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        # A webcam delivers ~30 fps and the vision loop takes 8: read in order, the
        # driver's queue fills and every frame is ~0.5 s old. So a thread drains the
        # camera continuously and read() hands back only the newest frame.
        self._lock = threading.Lock()
        self._fresh = threading.Event()
        self._latest: Optional["np.ndarray"] = None
        self._running = True
        self._thread = threading.Thread(target=self._drain, name="j10-webcam", daemon=True)
        self._thread.start()

    def _drain(self) -> None:
        while self._running:
            ok, frame = self._cap.read()
            if not ok:
                time.sleep(0.05)  # unplugged or failing: read() times out, the watchdog acts
                continue
            with self._lock:
                self._latest = frame
            self._fresh.set()

    def read(self) -> Optional["np.ndarray"]:
        """The newest frame not handed out before, or ``None`` if none came in time."""
        if not self._fresh.wait(self._READ_TIMEOUT_S):
            return None
        with self._lock:
            self._fresh.clear()
            return self._latest

    def close(self) -> None:
        self._running = False
        self._thread.join(timeout=2.0)
        self._cap.release()


class SyntheticFrameSource:
    """Hands back a fixed, deterministic sequence of frames. Used by tests, and useful for
    dry-running the node's timing/logging against a known scene with no camera at all."""

    def __init__(self, frames: Sequence["np.ndarray"], loop: bool = True):
        self._frames = list(frames)
        self._loop = loop
        self._i = 0

    def read(self) -> Optional["np.ndarray"]:
        if not self._frames:
            return None
        if self._i >= len(self._frames):
            if not self._loop:
                return None
            self._i = 0
        frame = self._frames[self._i]
        self._i += 1
        return frame

    def close(self) -> None:
        pass


_IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp"}


def camera_rotation() -> int:
    """The Pi camera's mounting (``J10_CV_CAMERA_ROTATION_DEG``, default 180 on JN-10).
    The command-line tools have no CVNodeConfig of their own, so they read it here."""
    return CVNodeConfig.from_env().camera_rotation_deg


def frames_from(source: str, width: int, height: int, autofocus: bool = False) -> Iterator["np.ndarray"]:
    """Frames for the command-line tools (``j10-detect``, ``j10-scan``): ``"picamera2"``
    for the Pi camera, an image file (one frame), a video file, or a webcam index."""
    if source == "picamera2":
        camera = PiCamera2Source(width, height, autofocus=autofocus)
        try:
            while True:
                yield camera.read()
        finally:
            camera.close()
    elif Path(source).suffix.lower() in _IMAGE_SUFFIXES:
        image = cv2.imread(source)
        if image is None:
            raise SystemExit(f"could not read image {source}")
        yield image
    else:
        # A video file path, or a bare number for a webcam index.
        capture = cv2.VideoCapture(int(source) if source.isdigit() else source)
        if not capture.isOpened():
            raise SystemExit(f"could not open {source}")
        try:
            while True:
                ok, frame = capture.read()
                if not ok:
                    return
                yield frame
        finally:
            capture.release()


@dataclass(frozen=True)
class VideoStreamSettings:
    port: int
    width: int
    height: int
    bitrate: int
    fps: int
    profile: str = "baseline"


def create_frame_source(config: CVNodeConfig) -> FrameSource:
    if config.camera_backend == "picamera2":
        stream = None
        if config.video_stream_port:
            stream = VideoStreamSettings(config.video_stream_port, config.video_stream_width,
                                         config.video_stream_height, config.video_stream_bitrate,
                                         config.video_stream_fps, config.video_stream_profile)
        return PiCamera2Source(config.frame_width, config.frame_height,
                               rotation_deg=config.camera_rotation_deg, stream=stream)
    if config.camera_backend == "opencv":
        return OpenCVCameraSource(config.opencv_device_index, config.frame_width, config.frame_height)
    if config.camera_backend == "synthetic":
        raise ValueError(
            "camera_backend='synthetic' has no default frames to hand back — construct "
            "SyntheticFrameSource directly and pass it to CVNode(frame_source=...) "
            "(tests/dry-runs only, not selectable via config alone)"
        )
    raise ValueError(f"unknown camera_backend {config.camera_backend!r}")
