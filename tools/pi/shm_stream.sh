#!/bin/sh
# shm_stream.sh — the camera's live video to SHM while the camera node runs vision on it.
#
# The boot stream (~/jn10_rtmp.sh) runs rpicam-vid, which takes the whole camera, so it
# and the camera node can't run together. This runs the camera node with its own video
# output on (hardware H.264, see cv_node/video_stream.py) and relays that to SHM's
# MediaMTX exactly like jn10_rtmp.sh does (same ~/jn10-stream.env, same address).
#
#   ./tools/pi/shm_stream.sh        camera node + stream to SHM (Ctrl-C stops both)
#
# Needs internet on the Pi (ESAM 2), so the bridge can't reach the FC over the drone
# WiFi at the same time; on the TELEM2 wire it can. 4:3 picture (960x720), because the
# stream comes from the same image vision uses.
set -u
REPO_ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
. "$HOME/jn10-stream.env" || exit 1
command -v ffmpeg >/dev/null || { echo "ffmpeg missing: sudo apt install -y ffmpeg"; exit 1; }
PORT=8554
Q="?user=$J10_CV_STREAM_USER&pass=$J10_CV_STREAM_PASS"

# The boot stream holds the camera: stop it (a reboot starts it again).
pkill -f "[j]n10_rtmp.sh"; pkill -f "[j]n10_h264.sh"; pkill -x rpicam-vid; pkill -x ffmpeg; sleep 1

export J10_CV_VIDEO_STREAM_PORT=$PORT
export J10_CV_VIDEO_STREAM_WIDTH=960 J10_CV_VIDEO_STREAM_HEIGHT=720
export J10_CV_VIDEO_STREAM_FPS=${CAM_FPS:-20} J10_CV_VIDEO_STREAM_BITRATE=${CAM_BITRATE:-1500000}
"$REPO_ROOT/run.sh" camera &
CAMERA=$!
trap 'kill $CAMERA 2>/dev/null; pkill -x ffmpeg; exit 0' INT TERM

# Wait for the camera node's video port (model loading takes a few seconds), so the
# relay doesn't burn its retries on "connection refused".
for _ in $(seq 1 60); do
  python3 -c "import socket; socket.create_connection(('127.0.0.1', $PORT), 1).close()" 2>/dev/null && break
  sleep 1
done

while kill -0 $CAMERA 2>/dev/null; do
  for base in "$J10_CV_STREAM_URL" "${J10_CV_STREAM_URL_ALT:-}"; do
    [ -n "$base" ] || continue
    kill -0 $CAMERA 2>/dev/null || break
    echo "$(date +%T) relaying to ${base}/${J10_CV_STREAM_NAME}"
    ffmpeg -hide_banner -loglevel error -nostdin -fflags +genpts+nobuffer \
      -use_wallclock_as_timestamps 1 -f h264 -i "tcp://127.0.0.1:$PORT" -map 0:v:0 -c:v copy -an \
      -f flv "${base}/${J10_CV_STREAM_NAME}${Q}" 2>&1 | sed 's/pass=[^& ]*/pass=***/g'
    echo "$(date +%T) relay ended, retrying"; sleep 3
  done
done
