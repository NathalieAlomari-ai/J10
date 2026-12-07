#!/usr/bin/env bash
#
# pwlink.sh — run the J10 bridge over the drone's PW-Link WiFi: no cable between the Pi
# and the flight controller. For BENCH TESTS: over WiFi a dropout stops the obstacle data,
# and with CP_GO_NO_DATA=1 PX4 then stops braking. Fly the brake on the TELEM2 wires.
#
#   ./tools/pi/pwlink.sh wifi     move the Pi onto the drone WiFi (temporary; ssh drops,
#                                 reconnect at the Pi's 192.168.4.x address)
#   ./tools/pi/pwlink.sh bridge   start the bridge on the PW-Link (Ctrl-C stops it)
#   ./tools/pi/pwlink.sh undo     back to ESAM 2 (a reboot does the same)
#   ./tools/pi/pwlink.sh status   which WiFi, which address, is the drone heard
#
# Nothing is saved: no WiFi priority, no bridge config, no FC parameter is changed.

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DRONE_WIFI="${DRONE_WIFI:-CUAV drone}"   # NetworkManager name of CUAVWLink_c97e77 on the Pi
HOME_WIFI="${HOME_WIFI:-ESAM 2}"
LINK="${J10_PWLINK:-udpin:0.0.0.0:14550}"

say() { printf '\033[36m==>\033[0m %s\n' "$*"; }
die() { printf '\033[31mERROR\033[0m %s\n' "$*" >&2; exit 1; }

nm_up() {  # bring a saved WiFi up, detached so it survives the ssh session dropping
  local con="$1"
  if nmcli -t -f NAME con show | grep -qxF "$con"; then :; else die "no saved WiFi called '$con' (nmcli con show)"; fi
  say "switching WiFi to '$con' in 2 s - this ssh session will drop"
  sudo systemd-run --quiet --on-active=2 --unit="pwlink-wifi-$RANDOM" nmcli con up "$con"
}

case "${1:-}" in
  wifi)
    nm_up "$DRONE_WIFI"
    say "reconnect from the laptop (on CUAVWLink_c97e77): look for the Pi at 192.168.4.2-.5"
    ;;
  undo)
    nm_up "$HOME_WIFI"
    ;;
  status)
    nmcli -t -f active,ssid dev wifi | grep '^yes' || echo "no WiFi"
    hostname -I
    timeout 6 python3 - <<'EOF' || true
import socket
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
try:
    s.bind(("0.0.0.0", 14550))
except OSError as e:
    raise SystemExit(f"port 14550 busy ({e}) - is the bridge already running?")
s.settimeout(5)
try:
    data, addr = s.recvfrom(2048)
    print(f"drone heard: {len(data)} bytes from {addr[0]}:{addr[1]}")
except socket.timeout:
    print("nothing heard on UDP 14550 in 5 s - not on the drone WiFi, or the drone is off")
EOF
    ;;
  bridge)
    nmcli -t -f active,ssid dev wifi | grep -q '^yes:CUAVWLink' \
      || die "the Pi is not on the drone WiFi: run '$0 wifi' first"
    # 10 Hz instead of 20: setpoints + obstacle scans then use about 2.3 KB/s of the
    # PW-Link's serial line instead of 4.7 KB/s. PX4 drops obstacle data after 0.5 s,
    # so 10 Hz still leaves 5 messages of margin.
    # A leftover bridge still bound to 14550 (pymavlink sets SO_REUSEADDR) steals the
    # drone's packets, and the new one then can't send: PX4's obstacle data goes stale.
    if pgrep -f j10-mavlink-bridge >/dev/null; then
      die "a bridge is already running (pkill -f j10-mavlink-bridge)"
    fi
    export J10_BRIDGE_SERIAL_PORT="$LINK"
    export J10_BRIDGE_SETPOINT_RATE_HZ="${J10_BRIDGE_SETPOINT_RATE_HZ:-10}"
    # The brake data also to the phone app on the drone WiFi (broadcast, its own port).
    export J10_BRIDGE_APP_BROADCAST="${J10_BRIDGE_APP_BROADCAST:-192.168.4.255:14551}"
    # And where the Pi's own video is (tools/pi/local_stream.sh): the app plays this.
    # (In its own variable: a "}" inside ${VAR-default} would end the default early.)
    app_video='http://{ip}:8889/jn10/whep'
    export J10_BRIDGE_APP_VIDEO_URL="${J10_BRIDGE_APP_VIDEO_URL-$app_video}"
    exec "$REPO_ROOT/run.sh" bridge
    ;;
  *)
    sed -n '3,14p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    exit 1
    ;;
esac
