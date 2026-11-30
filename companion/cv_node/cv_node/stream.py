"""Live video from JN-10 to the SHM dashboard.

The same path the DJI drones use, from the media server on:

    Pi camera -> H.264 (the Pi's hardware encoder) -> RTMP -> mediamtx (UAT server)
              -> WebRTC for the SHM screen, HLS for the server-side AI

A DJI drone's RC pushes ``rtmp://<server>:1935/<drone serial>``; JN-10's Pi pushes
``rtmp://<server>:1935/<stream name>`` to the same mediamtx, which then serves it on
``<server>:8889/<name>`` (WebRTC) and ``<server>:8888/<name>/index.m3u8`` (HLS) like any
other stream. Showing it in the SHM screen and linking it to the drone is the backend's
job, not this module's.

**One camera, two jobs.** libcamera lets one process open the camera, and the CV node
already has it. So the CV node streams: the camera's ISP produces a 960x720 frame for the
hardware encoder and a 320x240 copy for obstacle avoidance and detection, both from the
same exposure (see ``camera.PiCamera2Source``). The stream costs the CPU almost nothing:
encoding is in hardware and ffmpeg only repackages (``-c copy``).

**The stream never gets in the way of flying.** It runs on its own: if the network drops
or ffmpeg dies, a background thread restarts it with a growing pause, and nothing here
ever raises into the vision loop.

The stream's login (``J10_CV_STREAM_USER`` / ``J10_CV_STREAM_PASS``) comes from the
environment, never from git, and is never logged.

``j10-stream`` is a quick test without the CV node: the camera straight to the server.
"""

from __future__ import annotations

import argparse
import logging
import re
import shutil
import signal
import subprocess
import sys
import threading
from pathlib import Path
from typing import Any, Callable, List, Optional
from urllib.parse import quote

from .config import CVNodeConfig

log = logging.getLogger("j10.cv_node.stream")

_SERIAL_PATH = Path("/proc/device-tree/serial-number")
_NAME_OK = re.compile(r"^[A-Za-z0-9._~-]+$")


def default_stream_name(serial_path: Path = _SERIAL_PATH) -> str:
    """``jn10-`` + the Pi's own serial number (its last 8 characters): different for every
    drone, the same on every boot, and never one of the DJI drones' serials."""
    try:
        serial = serial_path.read_bytes().decode("ascii", "ignore").strip("\x00 \n").lower()
    except OSError:
        serial = ""
    return f"jn10-{serial[-8:]}" if serial else "jn10"


def stream_name(config: CVNodeConfig) -> str:
    name = config.stream_name or default_stream_name()
    if not _NAME_OK.match(name):
        raise ValueError(f"stream name {name!r}: use letters, digits, '-', '_' or '.' only")
    return name


def build_url(config: CVNodeConfig) -> str:
    """``rtmp://<server>:1935/<name>``, plus ``?user=...&pass=...`` when the server wants
    a login (mediamtx's way of taking one over RTMP)."""
    base = config.stream_url.rstrip("/")
    if not base.startswith("rtmp://"):
        raise ValueError(f"J10_CV_STREAM_URL must start with rtmp:// (got {mask(base)!r})")
    url = f"{base}/{stream_name(config)}"
    if config.stream_user or config.stream_pass:
        url += f"?user={quote(config.stream_user, safe='')}&pass={quote(config.stream_pass, safe='')}"
    return url


def mask(url: str) -> str:
    """The URL with any password replaced, for logs and the screen."""
    return re.sub(r"(pass=)[^&]*", r"\1***", url)


def viewer_urls(config: CVNodeConfig) -> str:
    """Where the stream shows up, on mediamtx's default ports."""
    host = re.sub(r"^rtmp://", "", config.stream_url.rstrip("/")).split("/")[0].split(":")[0]
    name = stream_name(config)
    return f"WebRTC http://{host}:8889/{name}  |  HLS http://{host}:8888/{name}/index.m3u8"


# -- streaming from the CV node's camera -------------------------------------------------------

class Streamer:
    """Keeps the hardware encoder pushing to the server, restarting it when it drops.

    ``picam2`` is the running ``Picamera2`` that the CV node reads from. The encoder and
    output factories default to picamera2's own ``H264Encoder`` and ``FfmpegOutput``;
    tests pass fakes.
    """

    def __init__(self, picam2: Any, config: CVNodeConfig,
                 encoder_factory: Optional[Callable[[], Any]] = None,
                 output_factory: Optional[Callable[[str], Any]] = None,
                 check_interval_s: float = 2.0, first_retry_s: float = 5.0, max_retry_s: float = 60.0):
        self._picam2 = picam2
        self._config = config
        self._url = build_url(config)
        self._encoder_factory = encoder_factory or self._default_encoder
        self._output_factory = output_factory or self._default_output
        self._check_interval_s = check_interval_s
        self._first_retry_s = first_retry_s
        self._max_retry_s = max_retry_s
        self._retry_s = first_retry_s
        self._output: Any = None
        self._running = False
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self.restarts = 0

    def _default_encoder(self) -> Any:
        from picamera2.encoders import H264Encoder  # noqa: PLC0415 — Pi only

        cfg = self._config
        # repeat: SPS/PPS before every keyframe, so a viewer joining late can start.
        # iperiod: a keyframe every second, so it doesn't wait long.
        return H264Encoder(bitrate=cfg.stream_bitrate_kbps * 1000, repeat=True, iperiod=cfg.stream_fps)

    @staticmethod
    def _default_output(url: str) -> Any:
        from picamera2.outputs import FfmpegOutput  # noqa: PLC0415 — Pi only

        return FfmpegOutput(f"-f flv {url}")

    @property
    def url_for_logs(self) -> str:
        return mask(self._url)

    def _start_once(self) -> bool:
        try:
            self._output = self._output_factory(self._url)
            self._picam2.start_encoder(self._encoder_factory(), self._output)
            self._running = True
            return True
        except Exception as exc:  # noqa: BLE001 — the stream must never take the node down
            log.warning("live stream didn't start (%s): retrying in %.0f s", exc, self._retry_s)
            self._running = False
            return False

    def _stop_once(self) -> None:
        if not self._running:
            return
        self._running = False
        try:
            self._picam2.stop_encoder()
        except Exception:  # noqa: BLE001
            log.debug("stop_encoder failed", exc_info=True)

    def alive(self) -> bool:
        """ffmpeg exits when the connection to the server breaks."""
        proc = getattr(self._output, "ffmpeg", None)
        return self._running and proc is not None and proc.poll() is None

    def start(self) -> None:
        log.info("live stream to %s", self.url_for_logs)
        log.info("watch it at %s", viewer_urls(self._config))
        self._start_once()
        self._thread = threading.Thread(target=self._supervise, name="stream", daemon=True)
        self._thread.start()

    def check(self) -> None:
        """One supervision step (the background thread calls this every few seconds)."""
        if self.alive():
            self._retry_s = self._first_retry_s
            return
        self._stop_once()
        log.warning("live stream down: reconnecting")
        self.restarts += 1
        if self._start_once():
            return
        self._retry_s = min(self._retry_s * 2, self._max_retry_s)

    def _supervise(self) -> None:
        while not self._stop.wait(self._check_interval_s if self.alive() else self._retry_s):
            self.check()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5.0)
        self._stop_once()


# -- j10-stream: the camera straight to the server, no CV node --------------------------------

def quick_test_commands(config: CVNodeConfig, url: str) -> tuple[List[str], List[str]]:
    """rpicam-vid (the camera, hardware H.264 on stdout) piped into ffmpeg (RTMP)."""
    camera_app = shutil.which("rpicam-vid") or shutil.which("libcamera-vid") or "rpicam-vid"
    camera = [
        camera_app, "-t", "0", "-n",
        "--width", str(config.stream_width), "--height", str(config.stream_height),
        "--framerate", str(config.stream_fps),
        "--bitrate", str(config.stream_bitrate_kbps * 1000),
        "--intra", str(config.stream_fps), "--inline",
        "--rotation", str(config.camera_rotation_deg),
        "-o", "-",
    ]
    ffmpeg = [
        "ffmpeg", "-hide_banner", "-loglevel", "warning",
        "-f", "h264", "-framerate", str(config.stream_fps), "-i", "-",
        "-c", "copy", "-f", "flv", url,
    ]
    return camera, ffmpeg


def main() -> int:
    parser = argparse.ArgumentParser(description="Send the Pi camera straight to the SHM "
                                     "media server, without the CV node (a quick test).")
    parser.add_argument("--print-name", action="store_true", help="print the stream name and exit")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)-8s %(message)s")
    config = CVNodeConfig.from_env()

    if args.print_name:
        print(stream_name(config))
        return 0
    if not config.stream_url:
        print("J10_CV_STREAM_URL isn't set: put the server in ~/jn10-stream.env (TESTING.md)")
        return 1
    if shutil.which("ffmpeg") is None:
        print("ffmpeg isn't installed: sudo apt install -y ffmpeg")
        return 1

    url = build_url(config)
    camera_cmd, ffmpeg_cmd = quick_test_commands(config, url)
    print(f"streaming {config.stream_width}x{config.stream_height} @ {config.stream_fps} fps "
          f"to {mask(url)}")
    print(f"watch it at {viewer_urls(config)}")
    print("Ctrl-C to stop. (The camera program can't run at the same time.)")

    camera = subprocess.Popen(camera_cmd, stdout=subprocess.PIPE)
    ffmpeg = subprocess.Popen(ffmpeg_cmd, stdin=camera.stdout)
    camera.stdout.close()  # ffmpeg owns the pipe now

    def _shutdown(_signum, _frame):
        for proc in (camera, ffmpeg):
            if proc.poll() is None:
                proc.terminate()

    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)
    code = ffmpeg.wait()
    _shutdown(None, None)
    camera.wait(timeout=5)
    if code not in (0, 255, -signal.SIGTERM):  # 255 / SIGTERM: stopped with Ctrl-C
        print(f"ffmpeg stopped with code {code}: check the server address, the stream "
              f"login, and that the Pi can reach the server (ping it)")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
