#!/usr/bin/env bash
# The UGV's own speed, battery, gear and mileage, live from its RS485 display bus
# (USB485 adapter, CH340, 115200 8N1). Every run is logged to logs/.
#
#   ./stream.sh                    the only /dev/ttyUSB*
#   ./stream.sh /dev/ttyUSB1       that adapter
#   ./stream.sh --seconds 60       stop after a minute (any other RE.py live option works too)
#
# On screen: each field's latest value, yellow for a second when it changes; speed with its
# min / max. Space marks an event in the log ("now I reached the top speed"); q or Ctrl-C quits.
#
#   logs/live_<time>.log   the raw bus: python3 RE.py live --replay <it>, or sniff / analyze
#   logs/live_<time>.csv   every decoded field: t, field, name, value
#
# A and B either way round: swapped wires are decoded in software.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
args=()
case "${1:-}" in
  -h|--help) sed -n '2,15p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
  /dev/*)    args+=(--port "${1}"); shift ;;
esac
mkdir -p "${here}/logs"
stamp="$(date +%Y%m%d_%H%M%S)"
exec python3 "${here}/RE.py" live "${args[@]}" \
  --log "${here}/logs/live_${stamp}.log" --csv "${here}/logs/live_${stamp}.csv" "$@"
