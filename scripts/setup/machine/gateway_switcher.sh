#!/usr/bin/env bash
# The Starlink <-> 4G gateway switcher (ugv/tools/network/gateway_switcher.py, the Pi's, ported):
# the console's 4G / STARLINK buttons and the Android app's switch go to it, on UDP 5005.
#
#   ./scripts/setup/machine/gateway_switcher.sh --dry-run --dev enP7s7    what it WOULD do here; changes nothing
#   sudo ./scripts/setup/machine/gateway_switcher.sh --run --dev enP7s7   in this terminal, until Ctrl-C
#   sudo ./scripts/setup/machine/gateway_switcher.sh --dev enP7s7         as a service: from boot, restarted if it dies
#   sudo ./scripts/setup/machine/gateway_switcher.sh --remove
#   ./scripts/setup/machine/gateway_switcher.sh --status                  what a running one says
#   ./scripts/setup/machine/gateway_switcher.sh --ask 4g                  switch it (--host X: on another machine)
#
# Wi-Fi (the DGX, Dec 9 2026): Starlink and the 4G router are Wi-Fi networks, NetworkManager profiles UGV and
# Tselhome-1837 (passwords and addresses in the profiles), and the DGX's radio joins one or the other:
#   sudo ./scripts/setup/machine/gateway_switcher.sh --wifi wlP9s9        as a service, from boot
#   ./scripts/setup/machine/gateway_switcher.sh --run --wifi wlP9s9       in this terminal (no root needed)
#   --starlink-wifi UGV  --4g-wifi Tselhome-1837                          other profile names
#
# Every other option goes to the switcher (python3 ugv/tools/network/gateway_switcher.py -h):
#   --vlan 20  --starlink 192.168.1.1,192.168.1.150/24  --4g 192.168.8.1,192.168.8.150/24
#   --cctv 192.168.8.161,192.168.8.162,192.168.8.163  --dns 1.1.1.1,8.8.8.8  --initial starlink  --no-setup
#
# --dev is the port the TL-SG108E is on: the Raspberry Pi's eth0, the DGX's enP7s7 (`ip -br link`).
# IT TAKES OVER THE DEFAULT ROUTE: this machine's internet then goes through Starlink or the Orbit,
# not its Wi-Fi. A wrong --dev, or no modem on the switch, and it has none. --dry-run first.
# Logs: journalctl -u ugv-gateway-switcher -f
# ── Load the shared library ─────────────────────────────────────────────────
case "${1:-}" in
  -h|--help) sed -n '2,/^# ── Load/{/^# ── Load/!p}' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

TOOL="${UGV_PROJECT}/tools/network/gateway_switcher.py"
UNIT=/etc/systemd/system/ugv-gateway-switcher.service
MODE=install; DEV=""; WIFI=""; HOST=""; ASK=""; PASS=()
while [ $# -gt 0 ]; do
  case "${1}" in
    --dry-run) MODE=dry ;;
    --run)     MODE=run ;;
    --remove)  MODE=remove ;;
    --status)  MODE=ask; ASK=status ;;
    --ask)     [ $# -ge 2 ] || die "--ask needs status, starlink or 4g"; MODE=ask; ASK="${2}"; shift ;;
    --host)    [ $# -ge 2 ] || die "--host needs a value"; HOST="${2}"; shift ;;
    --dev)     [ $# -ge 2 ] || die "--dev needs the interface (ip -br link)"; DEV="${2}"; PASS+=(--dev "${2}"); shift ;;
    --wifi)    [ $# -ge 2 ] || die "--wifi needs the Wi-Fi interface (ip -br link: wlP9s9 on the DGX)"; WIFI="${2}"; PASS+=(--wifi "${2}"); shift ;;
    *)         PASS+=("${1}") ;;
  esac
  shift
done

case "${MODE}" in
  ask)
    args=(--ask "${ASK}")
    [ -n "${HOST}" ] && args+=(--host "${HOST}")
    exec python3 "${TOOL}" "${args[@]}" "${PASS[@]}" ;;
  dry)
    heading "gateway switcher, dry run: the changes are printed, not made (Ctrl-C to stop)"
    [ -n "${DEV}" ] || warn "no --dev: the Pi's eth0"
    exec python3 "${TOOL}" --dry-run "${PASS[@]}" ;;
  remove)
    need_root
    systemctl disable --now ugv-gateway-switcher 2>/dev/null || true
    rm -f "${UNIT}" && systemctl daemon-reload
    ok "removed (the routes it set stay until the next reboot or a network restart)"
    exit 0 ;;
esac

if [ -n "${WIFI}" ]; then
  ip link show "${WIFI}" >/dev/null 2>&1 || die "no interface ${WIFI} on this machine (ip -br link)"
  if [ "${MODE}" = "run" ]; then          # nmcli with this session's NetworkManager rights: no root
    heading "gateway switcher, Wi-Fi on ${WIFI} (Ctrl-C to stop)"
    exec python3 "${TOOL}" "${PASS[@]}"
  fi
  need_root
  # One switcher on UDP 5005: one started by hand in a desktop session gives way to the service.
  if pgrep -f "[g]ateway_switcher.py --wifi" >/dev/null 2>&1 && ! systemctl is-active --quiet ugv-gateway-switcher; then
    step "stopping the switcher started by hand (the service takes over)"
    pkill -f "[g]ateway_switcher.py --wifi" || true
    sleep 1
  fi
else
need_root
[ -n "${DEV}" ] || die "--dev: the port the switch is on (the Pi: eth0, the DGX: enP7s7; ip -br link)"
ip link show "${DEV}" >/dev/null 2>&1 || die "no interface ${DEV} on this machine (ip -br link)"
now="$(ip -4 route show default | head -1)"
case "${now}" in
  *" dev ${DEV} "*|*" dev ${DEV}."*|"") ;;
  *) warn "the internet goes through ${now#*dev } now; from here on it goes through ${DEV} (Starlink / 4G)" ;;
esac
fi

if [ "${MODE}" = "run" ]; then
  heading "gateway switcher on ${DEV} (Ctrl-C to stop; the routes it set stay)"
  exec python3 "${TOOL}" "${PASS[@]}"
fi

heading "installing ${UNIT}"
if systemctl is-active --quiet ugv-gateway-switcher; then systemctl stop ugv-gateway-switcher; fi
cat > "${UNIT}" <<EOF
[Unit]
Description=UGV Starlink/4G gateway switcher (UDP 5005)
After=network-online.target
Wants=network-online.target

[Service]
ExecStart=/usr/bin/python3 ${TOOL} ${PASS[*]}
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF
systemctl daemon-reload
systemctl enable --now ugv-gateway-switcher
ok "running: python3 ${TOOL##*/} ${PASS[*]}"
step "logs:   journalctl -u ugv-gateway-switcher -f"
step "state:  ./scripts/setup/machine/gateway_switcher.sh --status"
