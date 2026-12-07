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

# Each part restarts itself if it ends, so one hiccup doesn't take the stream (or the
# brake) down for the rest of the session: the camera node exits on purpose when the
# camera hangs (camera_stall_timeout_s), and the bridge re-attaches to the new node's data
# by itself.
keep_running() {  # keep_running <name> <command...>
  name=$1; shift
  while :; do
    "$@"
    echo "$(date +%T) $name exited ($?), restarting in 2 s"
    sleep 2
  done
}
keep_running mediamtx "$MTX/mediamtx" "$MTX/mediamtx.yml" &
MEDIAMTX=$!

# Health log on the SD card (the Pi keeps no logs across a reboot): every 5 s the SoC
# temperature, vcgencmd's throttle flags (0x50005 etc. = undervoltage/throttling now and
# since boot) and the load. After the Pi drops out, the last lines say whether it was
# power, heat, or neither. Capped at ~1 MB.
HEALTH="$HOME/j10_health.log"
( while :; do
    [ -f "$HEALTH" ] && [ "$(stat -c %s "$HEALTH")" -gt 1000000 ] && mv "$HEALTH" "$HEALTH.old"
    echo "$(date '+%F %T') $(vcgencmd measure_temp) $(vcgencmd get_throttled) load=$(cut -d' ' -f1 /proc/loadavg)" >> "$HEALTH"
    sleep 5
  done ) &
HEALTH_LOG=$!
export J10_CV_VIDEO_STREAM_PORT=$CAM_PORT
# 960x720 @ 15 fps, 0.8 Mbit/s. 1.2 Mbit/s @ 20 looked fine on 2026-12-06, but that was
# measured with nobody watching: with the app playing it over the PW-Link (ESP8266) link
# loss hit ~31% and the app lost the drone (2026-12-07). 0.8 Mbit/s had 0% loss with a
# viewer on 2026-12-03. Was 640x480 @ 15, 0.5 Mbit/s: CAM_WIDTH=640 CAM_HEIGHT=480
# CAM_BITRATE=500000 to go back.
export J10_CV_VIDEO_STREAM_WIDTH=${CAM_WIDTH:-960} J10_CV_VIDEO_STREAM_HEIGHT=${CAM_HEIGHT:-720}
export J10_CV_VIDEO_STREAM_FPS=${CAM_FPS:-15} J10_CV_VIDEO_STREAM_BITRATE=${CAM_BITRATE:-800000}
# Evidence for tuning the person brake: every frame with a person in it (annotated .jpg,
# raw .png, scores .json), at most one per 2 s, capped at 200. EVIDENCE_DIR= turns it off.
export J10_CV_DETECT_SNAPSHOT_DIR="${EVIDENCE_DIR-$HOME/j10_evidence}"
keep_running "camera node" "$REPO_ROOT/run.sh" camera &
CAMERA=$!
# The loops first, then what they run (run.sh execs the node; it stops on SIGINT).
trap 'kill $CAMERA $MEDIAMTX $HEALTH_LOG 2>/dev/null; pkill -INT -f "[j]10-cv-node"; pkill -f "[m]ediamtx/mediamtx"; pkill -x ffmpeg; exit 0' INT TERM

while :; do
  for _ in $(seq 1 60); do   # wait for the camera node's video port (model loading, restarts)
    python3 -c "import socket; socket.create_connection(('127.0.0.1', $CAM_PORT), 1).close()" 2>/dev/null && break
    sleep 1
  done
  echo "$(date +%T) relaying camera -> rtsp://127.0.0.1:8554/jn10"
  ffmpeg -hide_banner -loglevel error -nostdin -fflags +genpts+nobuffer -use_wallclock_as_timestamps 1 \
    -f h264 -i "tcp://127.0.0.1:$CAM_PORT" -map 0:v:0 -c:v copy -an \
    -f rtsp -rtsp_transport tcp rtsp://127.0.0.1:8554/jn10
  echo "$(date +%T) relay ended, retrying"; sleep 2
done
