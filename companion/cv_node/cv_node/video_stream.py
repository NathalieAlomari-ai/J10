"""Live video for a person watching the bench test, from the camera the node already owns.

Only one program can open the Pi camera, and that's the camera node. So when a person wants
to watch, the node's own camera also feeds the Pi's hardware H.264 encoder (see
``camera.PiCamera2Source``), and this module sends the encoded video to one viewer over TCP:

    ffplay -fflags nobuffer -flags low_delay -framedrop -f h264 tcp://<Pi address>:8554

The one rule: **the stream never holds up the camera.** The encoder hands each frame to
``write()``, which only queues it and returns; a separate thread does the sending. If the
viewer or the WiFi can't keep up, frames are dropped, and the stream picks up again at the
next keyframe (a partial run of frames would only show as smeared video). Vision and the
brake don't wait for any of it.
"""

from __future__ import annotations

import io
import logging
import queue
import socket
import threading
from typing import Optional

log = logging.getLogger("j10.cv_node.video")

_NAL_SPS = 7  # H.264 sequence parameter set: the encoder repeats it before every keyframe


def starts_keyframe(data: bytes) -> bool:
    """Whether an encoder buffer begins a keyframe (SPS first, which ``repeat=True``
    puts in front of every IDR). Annex B start code is 00 00 01 or 00 00 00 01."""
    if data[:4] == b"\x00\x00\x00\x01":
        return len(data) > 4 and data[4] & 0x1F == _NAL_SPS
    if data[:3] == b"\x00\x00\x01":
        return len(data) > 3 and data[3] & 0x1F == _NAL_SPS
    return False


class EncoderSink(io.BufferedIOBase):
    """What picamera2's ``FileOutput`` writes to (it insists on a real binary file
    object): hands every encoder buffer to the server's non-blocking ``write``."""

    def __init__(self, server: "H264StreamServer"):
        super().__init__()
        self._server = server

    def writable(self) -> bool:
        return True

    def write(self, data) -> int:
        return self._server.write(data)


class H264StreamServer:
    """Accepts one viewer at a time on ``port`` (a new one replaces the old) and sends it
    the encoder's buffers through ``write`` (via ``EncoderSink`` for picamera2)."""

    def __init__(self, port: int, host: str = "0.0.0.0", max_queued: int = 30):
        self._queue: "queue.Queue[bytes]" = queue.Queue(maxsize=max_queued)
        self._client: Optional[socket.socket] = None
        self._lock = threading.Lock()
        self._resync = True  # drop until a keyframe: after connect and after any drop
        self._stop = threading.Event()
        self.dropped = 0
        self._server = socket.create_server((host, port), reuse_port=False)
        self._server.settimeout(0.5)
        self.port = self._server.getsockname()[1]
        self._threads = [threading.Thread(target=self._accept_loop, name="j10-video-accept", daemon=True),
                         threading.Thread(target=self._send_loop, name="j10-video-send", daemon=True)]
        for t in self._threads:
            t.start()
        log.info("live video on tcp port %d (bench only)", self.port)

    # -- the encoder's side: never blocks ------------------------------------------------

    def write(self, data: bytes) -> int:
        with self._lock:
            if self._client is None:
                return len(data)
            if self._resync:
                if not starts_keyframe(bytes(data[:5])):
                    return len(data)
                self._resync = False
            try:
                self._queue.put_nowait(bytes(data))
            except queue.Full:
                self.dropped += 1
                self._resync = True
                self._drain()
        return len(data)

    def flush(self) -> None:
        pass

    # -- network side ----------------------------------------------------------------------

    def _drain(self) -> None:
        while True:
            try:
                self._queue.get_nowait()
            except queue.Empty:
                return

    def _accept_loop(self) -> None:
        while not self._stop.is_set():
            try:
                conn, addr = self._server.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            conn.settimeout(2.0)
            with self._lock:
                old, self._client = self._client, conn
                self._resync = True
                self._drain()
            if old is not None:
                old.close()
            log.info("video viewer connected: %s", addr[0])

    def _send_loop(self) -> None:
        while not self._stop.is_set():
            try:
                data = self._queue.get(timeout=0.5)
            except queue.Empty:
                continue
            with self._lock:
                client = self._client
            if client is None:
                continue
            try:
                client.sendall(data)
            except OSError:
                with self._lock:
                    if self._client is client:
                        self._client = None
                        self._drain()
                client.close()
                log.info("video viewer left")

    def close(self) -> None:
        self._stop.set()
        self._server.close()
        with self._lock:
            client, self._client = self._client, None
        if client is not None:
            client.close()
        for t in self._threads:
            t.join(timeout=2.0)
