#!/usr/bin/env bash
# Install the Starlink <-> 4G gateway switcher as a service on this machine.
#
#   sudo ./scripts/setup/machine/gateway_switcher.sh \
#        --gateway starlink=192.168.1.1@enP7s7 --gateway 4g=192.168.8.1@enP7s7
#   sudo ./scripts/setup/machine/gateway_switcher.sh --remove
#
# The Raspberry Pi's gateway_switcher.py, now ugv/tools/network/gateway_switcher.py,
# as a systemd unit: it starts at boot, restarts if it dies, and logs to
# `journalctl -u ugv-gateway-switcher -f`.
#
# The interfaces are YOURS to give: the Pi had both routers on eth0, and this
# machine's names are different (`ip -br addr`). It REPLACES THE DEFAULT ROUTE,
# so a wrong interface takes this machine off the network — test first with
#   python3 ugv/tools/network/gateway_switcher.py --dry-run --gateway ... --gateway ...
# ── Load the shared library ─────────────────────────────────────────────────
case "${1:-}" in
  -h|--help) sed -n '2,15p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }
need_root

UNIT=/etc/systemd/system/ugv-gateway-switcher.service
if [ "${1:-}" = "--remove" ]; then
  systemctl disable --now ugv-gateway-switcher 2>/dev/null || true
  rm -f "${UNIT}" && systemctl daemon-reload
  ok "removed"
  exit 0
fi
[ $# -ge 4 ] || die "give both gateways: --gateway starlink=IP@DEV --gateway 4g=IP@DEV"

for a in "$@"; do
  case "${a}" in
    *@*) dev="${a##*@}"; ip link show "${dev}" >/dev/null 2>&1 || die "no interface ${dev} on this machine (ip -br addr)" ;;
  esac
done

heading "installing ${UNIT}"
cat > "${UNIT}" <<EOF
[Unit]
Description=UGV Starlink/4G gateway switcher (UDP 5005)
After=network-online.target
Wants=network-online.target

[Service]
ExecStart=/usr/bin/python3 ${UGV_PROJECT}/tools/network/gateway_switcher.py $*
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF
systemctl daemon-reload
systemctl enable --now ugv-gateway-switcher
ok "running. Logs: journalctl -u ugv-gateway-switcher -f"
