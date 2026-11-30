#!/usr/bin/env bash
#
# run.sh — start one JN-10 program on the Pi. Run ./test1.sh once first (it installs
# everything), then:
#
#   ./run.sh bridge   the bridge: talks to the flight controller (start this first)
#   ./run.sh camera   the camera: obstacles + people, and the RC brake
#   ./run.sh detect   human detection by itself: is it seeing people, and how fast?
#   ./run.sh scan     the barcode reader
#   ./run.sh stream   live video to the SHM dashboard by itself (camera program off)
#
# Each one runs until Ctrl-C. Settings can still be changed the usual way, e.g.
#   J10_BRIDGE_SERIAL_PORT=/dev/serial0 ./run.sh bridge
# The live video's server and login live in ~/jn10-stream.env, never in git. With it,
# ./run.sh camera also streams.
#
# Step-by-step testing: TESTING.md.

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VENV="$REPO_ROOT/companion/.venv"
MODEL="$REPO_ROOT/companion/cv_node/models/detect.tflite"

say() { printf '\033[36m==>\033[0m %s\n' "$*"; }
die() { printf '\033[31mERROR\033[0m %s\n' "$*" >&2; exit 1; }

usage() {
  sed -n '3,17p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
  exit "${1:-0}"
}

[[ $# -ge 1 ]] || usage 1
[[ -f "$VENV/bin/activate" ]] || die "not installed yet: run ./test1.sh first"
# shellcheck disable=SC1091
source "$VENV/bin/activate"

# The live video's server and login (J10_CV_STREAM_URL, _USER, _PASS): kept on this Pi
# only, because the password must never go into git or a chat. TESTING.md step 7.
STREAM_ENV="$HOME/jn10-stream.env"
if [[ -f "$STREAM_ENV" ]]; then
  set -a
  # shellcheck disable=SC1090
  source "$STREAM_ENV"
  set +a
fi

# Human detection needs the model file and the TFLite runtime. Both are optional
# downloads, so check instead of failing halfway through startup.
detection_ready() {
  [[ -f "$MODEL" ]] && python3 -c "import ai_edge_litert" 2>/dev/null
}

what="$1"; shift
case "$what" in
  bridge)
    # The flight controller over USB shows up as /dev/ttyACM0; the UART wires as
    # /dev/serial0. Use whichever is plugged in, unless told otherwise.
    if [[ -z "${J10_BRIDGE_SERIAL_PORT:-}" ]]; then
      if [[ -e /dev/ttyACM0 ]]; then
        export J10_BRIDGE_SERIAL_PORT=/dev/ttyACM0
      else
        export J10_BRIDGE_SERIAL_PORT=/dev/serial0
      fi
    fi
    say "bridge -> flight controller on $J10_BRIDGE_SERIAL_PORT"
    say "wait for: FC HEARTBEAT received"
    exec j10-mavlink-bridge "$@"
    ;;
  camera)
    export J10_CV_CAMERA_BACKEND="${J10_CV_CAMERA_BACKEND:-picamera2}"
    if [[ -z "${J10_CV_DETECT_ENABLED:-}" ]]; then
      if detection_ready; then
        export J10_CV_DETECT_ENABLED=1
      else
        export J10_CV_DETECT_ENABLED=0
      fi
    fi
    if [[ "$J10_CV_DETECT_ENABLED" == 1 ]]; then
      say "camera: obstacles + human detection + RC brake"
    else
      say "camera: obstacles + RC brake. Human detection OFF (model not installed: see TESTING.md step 4)"
    fi
    if [[ -n "${J10_CV_STREAM_URL:-}" ]]; then
      say "live video: ON, to the SHM server (name: $(j10-stream --print-name))"
    else
      say "live video: OFF (no ~/jn10-stream.env: see TESTING.md step 7)"
    fi
    exec j10-cv-node "$@"
    ;;
  detect)
    detection_ready || die "human detection isn't installed: see TESTING.md step 4"
    mkdir -p "$HOME/detect"
    say "photos of what it sees go to ~/detect"
    exec j10-detect picamera2 --max-frames 30 --save-dir "$HOME/detect" "$@"
    ;;
  scan)
    args=(--log "$HOME/scans.jsonl" --save-dir "$HOME/scans")
    if [[ -f "$HOME/products.csv" ]]; then
      args+=(--products "$HOME/products.csv")
      say "barcode reader, product list: ~/products.csv"
    else
      say "barcode reader, no product list (put one at ~/products.csv for expiry dates)"
    fi
    say "results go to ~/scans.jsonl, photos to ~/scans"
    exec j10-scan picamera2 "${args[@]}" "$@"
    ;;
  stream)
    [[ -n "${J10_CV_STREAM_URL:-}" ]] || die "no server set: create ~/jn10-stream.env (TESTING.md step 7)"
    exec j10-stream "$@"
    ;;
  -h|--help|help) usage 0 ;;
  *) printf 'unknown program: %s\n\n' "$what" >&2; usage 1 ;;
esac
