#!/usr/bin/env bash
# Join this machine to the Tailscale mesh — entirely inside Docker.
#
#   ./scripts/setup/starlink.sh              bring the mesh up here
#   ./scripts/setup/starlink.sh --status     who is on it
#   ./scripts/setup/starlink.sh --down       leave, keep the identity
#
# ── Why a container and not the machine ─────────────────────────────────────
#
# Nothing is installed on the host. tailscaled runs in the `tailscale` compose
# service, which shares the host's network namespace — so the tailscale0 it
# creates is the host's interface, and the host, every other container, and
# every ROS node all reach the mesh through it. Moving to the Jetson or the DGX
# is `docker compose up -d tailscale` and nothing else.
#
# It is a SEPARATE service because the rest are `docker compose run --rm`:
# they die when their command returns, and a VPN daemon that dies with the
# script that started it is not a VPN daemon.
#
# ── What this does not do ───────────────────────────────────────────────────
#
# It does not configure Starlink. A Starlink terminal is a plain DHCP router:
# plug the ethernet in and it works, and there is nothing here to set. What
# Starlink gives you is CGNAT — no inbound connections, no port forwarding, no
# public address — and that is precisely the problem Tailscale solves.
#
# zenoh-bridge-ros2dds is NOT installed and cannot be: every binary Eclipse
# publish needs glibc 2.38, and ROS 2 Humble is pinned to Ubuntu 22.04, which
# has 2.35. Tablets use rosbridge instead — see scripts/run/satellite.sh.
set -euo pipefail

_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }

TS="docker exec ugv-tailscale tailscale"
CN="ugv-tailscale"

MODE=up
while [ $# -gt 0 ]; do
  case "${1}" in
    --status)  MODE=status ;;
    --down)    MODE=down ;;
    -h|--help) sed -n '2,30p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *)         die "unknown option: ${1}" ;;
  esac
  shift
done

in_container && die "run this on the host — it manages a container"

command -v docker >/dev/null 2>&1 || die "docker is not installed"
cd "${UGV_REPO}/docker"

heading "Starlink + Tailscale"

# ── The daemon ──────────────────────────────────────────────────────────────
ts_running() { [ "$(docker inspect -f '{{.State.Running}}' "${CN}" 2>/dev/null)" = "true" ]; }

if [ "${MODE}" = "down" ]; then
  ts_running && ${TS} down >/dev/null 2>&1 || true
  docker compose stop tailscale >/dev/null 2>&1 || true
  ok "left the mesh — the identity is kept, bring it back with no arguments"
  exit 0
fi

if ! ts_running; then
  step "starting tailscaled"
  IMG="ugv:${UGV_SERVICE:-dev}"
  docker image inspect "${IMG}" >/dev/null 2>&1 \
    || die "${IMG} is not built. Run: ./scripts/ugv.sh image"
  docker compose up -d tailscale >/dev/null 2>&1 \
    || die "could not start the tailscale service"
  for _ in $(seq 1 20); do
    ${TS} status >/dev/null 2>&1 && break
    ts_running || die "tailscaled exited — docker logs ${CN}"
    sleep 1
  done
fi
ts_running || die "tailscaled is not running — docker logs ${CN}"
ok "tailscaled up ($(${TS} version 2>/dev/null | head -1))"

# ── Status ──────────────────────────────────────────────────────────────────
if [ "${MODE}" = "status" ]; then
  ${TS} status 2>&1 | sed 's/^/     /'
  echo
  step "this machine: $(${TS} ip -4 2>/dev/null | head -1)"
  exit 0
fi

# ── Join ────────────────────────────────────────────────────────────────────
if out_matches '^100\.' ${TS} ip -4; then
  ok "already on the mesh as $(${TS} ip -4 2>/dev/null | head -1)"
else
  step "log in with the SAME account you use on the tablet — that is what"
  step "puts them in one mesh. Open the URL below:"
  echo
  ${TS} up --ssh --accept-routes 2>&1 | sed 's/^/  /' \
    || die "tailscale up failed"
fi

IP="$(${TS} ip -4 2>/dev/null | head -1)"
[ -n "${IP}" ] || die "joined, but no address was assigned"

echo
ok "this machine is ${IP}"
step "peers:"
${TS} status 2>/dev/null | sed 's/^/        /' | head -8
echo
step "now stream to the tablet:"
step "   ./scripts/run/camera_segmentation.sh --devices 2      (the video)"
step "   ./scripts/run/satellite.sh --camera 2                 (the bridge)"
step "then in ROS Mobile: Robot IP ${IP}, Robot port 9090"
