#!/usr/bin/env python3
"""view_server.py: watch what the camera node sees, live, in a browser. BENCH ONLY.

The camera belongs to the camera node, so this doesn't open it. Start the camera with its
live view on, then this server, then open http://<Pi address>:8080 on a laptop or phone:

    J10_CV_DEBUG_VIEW_PATH=/dev/shm/j10_view.jpg ./run.sh camera
    python3 tools/pi/view_server.py            (Ctrl-C stops it)

It streams the node's picture (people boxes, brake state, distance) as MJPEG, which any
browser shows without a plugin. Standard library only. Stop it before flying: on the
drone's WiFi the picture shares the air with the MAVLink link.
"""

from __future__ import annotations

import argparse
import os
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PAGE = b"""<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>J10 camera</title>
<style>body{margin:0;background:#111;color:#ccc;font:14px sans-serif;text-align:center}
img{width:100%;max-width:960px;image-rendering:pixelated}</style></head>
<body><img src="/stream" alt="camera node view"><p>J10 camera node, live (bench only)</p></body></html>"""

BOUNDARY = b"j10frame"


def make_handler(path: str, max_fps: float):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):  # one line per viewer, not per request
            pass

        def do_GET(self):
            if self.path == "/":
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(PAGE)))
                self.end_headers()
                self.wfile.write(PAGE)
            elif self.path == "/stream":
                self._stream()
            else:
                self.send_error(404)

        def _stream(self):
            print(f"viewer connected: {self.client_address[0]}", flush=True)
            self.send_response(200)
            self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY.decode()}")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last_mtime = 0.0
            try:
                while True:
                    try:
                        mtime = os.stat(path).st_mtime
                        if mtime != last_mtime:
                            with open(path, "rb") as f:
                                jpg = f.read()
                            last_mtime = mtime
                            self.wfile.write(b"--" + BOUNDARY + b"\r\nContent-Type: image/jpeg\r\n"
                                             + f"Content-Length: {len(jpg)}\r\n\r\n".encode() + jpg + b"\r\n")
                            self.wfile.flush()
                    except FileNotFoundError:
                        pass  # camera node not running (yet), or its view is off
                    time.sleep(1.0 / max_fps)
            except (BrokenPipeError, ConnectionResetError):
                print(f"viewer left: {self.client_address[0]}", flush=True)

    return Handler


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--path", default="/dev/shm/j10_view.jpg", help="the camera node's view file")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--max-fps", type=float, default=4.0, help="never sends faster than this")
    args = parser.parse_args()
    server = ThreadingHTTPServer(("0.0.0.0", args.port), make_handler(args.path, args.max_fps))
    server.daemon_threads = True
    print(f"live view on http://0.0.0.0:{args.port} (from {args.path}); Ctrl-C stops it", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
