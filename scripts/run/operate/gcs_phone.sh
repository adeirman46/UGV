#!/usr/bin/env bash
# The operator console on a phone or tablet, over Tailscale: this console's own page
# (ugv/tools/gcs/web) served from the DGX's Tailscale address, talking to rosbridge on the
# same address. Wherever the phone has internet and Tailscale is on (same account), it shows
# what the desktop console shows: FRONT / REAR / IMX900, the map, the UGV's dashboard.
#
#   ./scripts/run/operate/gcs_phone.sh              open the printed http://100.x:8090/ on the phone
#   ./scripts/run/operate/gcs_phone.sh --port 8091
#
# The vehicle side must already run (rosbridge on :9090): gcs.sh, autonomy.sh or mission.sh.
# Only the Tailscale address listens: not the Wi-Fi, not the vehicle's switch.
# Not in a browser: the 4G / Starlink switch (UDP, the desktop console only) and a USB joystick.
# A camera crosses the link as JPEG, ~30-50 kB a frame at up to 10 fps: on a slow uplink, lower
# fps / width / jpeg_quality in ugv_camera/config/ipcams.yaml.
# tablet_teleop.sh is the older tablet page (ugv/tools/tablet) with its own cameras and bridge.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

PORT=8090
while [ $# -gt 0 ]; do
  case "${1}" in
    --port)    PORT="${2:?--port needs a number}"; shift ;;
    -h|--help) sed -n '2,/^# ── Load/{/^# ── Load/!p}' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)         die "unknown option: ${1}" ;;
  esac
  shift
done

ts_ip="$(tailscale ip -4 2>/dev/null | head -1 || true)"
[ -n "${ts_ip}" ] || ts_ip="$(ip -4 -o addr show tailscale0 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | head -1)"
[ -n "${ts_ip}" ] || die "this machine has no Tailscale address: ./scripts/setup/machine/starlink.sh signs it in"
ss -ltnH "sport = :${PORT}" | grep -q . && die "port ${PORT} is taken: --port N"
ss -ltnH "sport = :9090" | grep -q . \
  || warn "nothing listens on :9090 (rosbridge) yet: start the vehicle side, e.g. ./scripts/run/operate/gcs.sh --console"

heading "the console for a phone, over Tailscale"
step "on the phone: Tailscale on, then open  http://${ts_ip}:${PORT}/?host=${ts_ip}"
step "Ctrl-C stops it"
exec python3 -m http.server "${PORT}" --bind "${ts_ip}" --directory "${UGV_REPO}/ugv/tools/gcs/web"
