#!/bin/sh
# local_stream.sh — camera video to a phone on the drone's PW-Link WiFi, no internet needed,
# while the camera node runs vision on the same camera.
#
#   ./tools/pi/local_stream.sh      MediaMTX + camera node + relay (Ctrl-C stops all three)
#   then on the phone/laptop (on CUAVWLink_...):  http://<Pi address>:8889/jn10/
#   WHEP (what the app plays):                    http://<Pi address>:8889/jn10/whep
#
# Needs ~/mediamtx/ (binary + mediamtx.yml). The hardware encoder does the compression;
# MediaMTX only repackages it for WebRTC. Keep the bitrate low: the PW-Link carries the
# brake data too. Run the bridge separately: ./tools/pi/pwlink.sh bridge
set -u
REPO_ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
MTX="$HOME/mediamtx"
CAM_PORT=8600   # the camera node's raw H.264 (MediaMTX's own RTSP uses 8554)
[ -x "$MTX/mediamtx" ] || { echo "MediaMTX not installed in $MTX"; exit 1; }
command -v ffmpeg >/dev/null || { echo "ffmpeg missing: sudo apt install -y ffmpeg"; exit 1; }

# The boot stream holds the camera: stop it (a reboot starts it again).
pkill -f "[j]n10_rtmp.sh"; pkill -f "[j]n10_h264.sh"; pkill -x rpicam-vid; pkill -x ffmpeg; sleep 1

"$MTX/mediamtx" "$MTX/mediamtx.yml" &
MEDIAMTX=$!
export J10_CV_VIDEO_STREAM_PORT=$CAM_PORT
export J10_CV_VIDEO_STREAM_WIDTH=${CAM_WIDTH:-640} J10_CV_VIDEO_STREAM_HEIGHT=${CAM_HEIGHT:-480}
export J10_CV_VIDEO_STREAM_FPS=${CAM_FPS:-15} J10_CV_VIDEO_STREAM_BITRATE=${CAM_BITRATE:-500000}
# Evidence for tuning the person brake: every frame with a person in it (annotated .jpg,
# raw .png, scores .json), at most one per 2 s, capped at 200. EVIDENCE_DIR= turns it off.
export J10_CV_DETECT_SNAPSHOT_DIR="${EVIDENCE_DIR-$HOME/j10_evidence}"
"$REPO_ROOT/run.sh" camera &
CAMERA=$!
trap 'kill $CAMERA $MEDIAMTX 2>/dev/null; pkill -x ffmpeg; exit 0' INT TERM

for _ in $(seq 1 60); do   # wait for the camera node's video port (model loading)
  python3 -c "import socket; socket.create_connection(('127.0.0.1', $CAM_PORT), 1).close()" 2>/dev/null && break
  sleep 1
done
while kill -0 $CAMERA 2>/dev/null; do
  echo "$(date +%T) relaying camera -> rtsp://127.0.0.1:8554/jn10"
  ffmpeg -hide_banner -loglevel error -nostdin -fflags +genpts+nobuffer -use_wallclock_as_timestamps 1 \
    -f h264 -i "tcp://127.0.0.1:$CAM_PORT" -map 0:v:0 -c:v copy -an \
    -f rtsp -rtsp_transport tcp rtsp://127.0.0.1:8554/jn10
  echo "$(date +%T) relay ended, retrying"; sleep 2
done
kill $MEDIAMTX 2>/dev/null
