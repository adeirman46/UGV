#!/usr/bin/env bash
# The vehicle starts on its own at every boot of the DGX: the drive Teensy's firmware first (flashed only when
# it changed), then the whole autonomy stack (./scripts/run/system/autonomy.sh) without windows: rosbridge :9090
# for the phone app and the console, the H.264 video relay, the VLM, FAST-LIO2, Nav2, the mission, the drive.
#
#   sudo ./scripts/setup/machine/autostart.sh                install: from every boot, and start it now
#   sudo ./scripts/setup/machine/autostart.sh -- --no-vlm    the same, with options for autonomy.sh after --
#   sudo ./scripts/setup/machine/autostart.sh --remove       no more autostart (stops it now too)
#   ./scripts/setup/machine/autostart.sh --status            running? which firmware went on the Teensy last?
#   ./scripts/setup/machine/autostart.sh --flash             flash the Teensy now if src/ changed (service stopped)
#   ./scripts/setup/machine/autostart.sh --flash --force     flash it now whatever
#   ./scripts/setup/machine/autostart.sh --flash --dry-run   only say whether it would flash
#   sudo systemctl stop | start | restart ugv-autonomy       by hand
#   journalctl -u ugv-autonomy -f                            what it says (the flash and autonomy.sh)
#   ./scripts/run/system/restart.sh                          everything again: stop, flash, start, new windows
#
# THE TEENSY keeps its firmware with the power off, so it is NOT flashed at every boot: only when the firmware
# in scripts/low_level_control/RE_UGV_UART/src/ (+ include/, lib/, platformio.ini) is not the one it flashed last
# ON THIS BOARD (a hash + the board's USB serial in ~/.local/state/ugv/teensy_flashed), or when the Teensy is not
# running ours (it says USB_Serial, not UGV-DRIVE: a new or erased board) or sits in its bootloader. Put the
# firmware you want in src/ (ONE .cpp + usb_names.c), reboot (or --flash) and it goes on. A failed flash is
# logged and the vehicle starts with the firmware it had.
# TWO TEENSYS (since 2026-12-16: the RF remote on a rear Teensy, ethernet_combined/): only the drive Teensy is ever
# flashed from here, and only while it is the ONE Teensy on USB. The upload's soft reboot takes whichever Teensy
# it finds first, so with the rear one (UGV-RF-REAR) on USB too nothing is flashed: unplug it, then --flash.
# The upload is teensy_loader_cli (PlatformIO's teensy-cli, also in platformio.ini now): the default Teensy
# Loader is a GUI app that stays open and grabs the Teensy whenever it enters its bootloader.
#
# THE WINDOWS (rviz, the semantics view) open on the desktop when you log in, for the stack the service runs
# (./scripts/run/inspect/windows.sh --watch, from ~/.config/autostart, installed with the service); they come
# back each time the stack restarts. Closed one? ./scripts/run/inspect/windows.sh opens it again.
# While the service runs, autonomy.sh by hand refuses: two stacks on one Teensy fight over it (2026-12-10).
# ── Load the shared library ─────────────────────────────────────────────────
case "${1:-}" in
  -h|--help) sed -n '2,/^# ── Load/{/^# ── Load/!p}' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

SERVICE=ugv-autonomy
UNIT="/etc/systemd/system/${SERVICE}.service"
FW_DIR="${UGV_REPO}/scripts/low_level_control/RE_UGV_UART"
MODE=install; FORCE=0; DRY=0; PASS=()
while [ $# -gt 0 ]; do
  case "${1}" in
    --remove)  MODE=remove ;;
    --status)  MODE=status ;;
    --flash)   MODE=flash ;;
    --run)     MODE=run ;;              # what the service runs
    --force)   FORCE=1 ;;
    --dry-run) DRY=1 ;;
    --)        shift; PASS=("$@"); break ;;
    *)         die "unknown option: ${1} (autonomy.sh's options go after --)" ;;
  esac
  shift
done

# ── The drive Teensy ────────────────────────────────────────────────────────

# The rear Teensy of the RF remote (ethernet_combined/rear, UGV-RF-REAR) is never the one.
teensy_dev() { { ls /dev/serial/by-id/*Teensyduino* 2>/dev/null | grep -v '_UGV-RF-REAR_' | head -1; } || true; }

# Every Teensy on USB, running (a serial port) or in its bootloader.
teensy_count() {
  local n=0 d
  for d in /dev/serial/by-id/*Teensyduino*; do
    if [ -e "${d}" ]; then n=$((n + 1)); fi
  done
  for d in /sys/bus/usb/devices/*; do
    if [ "$(cat "${d}/idVendor" 2>/dev/null)" = "16c0" ] && [ "$(cat "${d}/idProduct" 2>/dev/null)" = "0478" ]; then
      n=$((n + 1))
    fi
  done
  echo "${n}"
}

rear_on_usb() { ls /dev/serial/by-id/*_UGV-RF-REAR_* >/dev/null 2>&1; }

# The board's USB serial number (usb-Teensyduino_<name>_<serial>-if00): a swapped Teensy is a new one.
teensy_serial() { local d; d="$(teensy_dev)"; d="${d%-if??}"; [ -n "${d}" ] && echo "${d##*_}"; }

# Ours enumerates as UGV-DRIVE (src/usb_names.c); a new or erased Teensy says USB_Serial (2026-12-13: a
# swapped board ran nothing of ours while the old stamp said "unchanged").
teensy_ours() { case "$(teensy_dev)" in *_UGV-DRIVE_*) return 0 ;; *) return 1 ;; esac; }

# In its bootloader (16c0:0478, HalfKay: no serial port), e.g. a flash cut short: it runs nothing.
teensy_in_bootloader() {
  local d
  for d in /sys/bus/usb/devices/*; do
    [ "$(cat "${d}/idVendor" 2>/dev/null)" = "16c0" ] && [ "$(cat "${d}/idProduct" 2>/dev/null)" = "0478" ] && return 0
  done
  return 1
}

fw_hash() {
  ( cd "${FW_DIR}" || exit 1
    { find src include lib -type f 2>/dev/null || true; } | LC_ALL=C sort | xargs -r sha256sum
    sha256sum platformio.ini ) | sha256sum | cut -d' ' -f1
}

# What the stamp records: this firmware on this board. A firmware change or a board change both flash.
fw_want() { echo "$(fw_hash)-$(teensy_serial || true)"; }

stamp_file() { echo "${XDG_STATE_HOME:-${HOME}/.local/state}/ugv/teensy_flashed"; }

flash_if_changed() {   # 0: the Teensy has src/'s firmware (now or already); 1: it has whatever it had
  local stamp want cpp pio loader hex
  stamp="$(stamp_file)"
  want="$(fw_want)"
  cpp="$(cd "${FW_DIR}/src" 2>/dev/null && ls -- *.cpp *.ino 2>/dev/null | tr '\n' ' ' || true)"
  local why=""
  if teensy_in_bootloader; then why="the Teensy is in its bootloader (running nothing)"
  elif [ -n "$(teensy_dev)" ] && ! teensy_ours; then why="the Teensy is not running our firmware ($(basename "$(teensy_dev)"))"
  elif [ "${FORCE}" = "1" ]; then why="--force"
  elif [ ! -f "${stamp}" ]; then why="no flash recorded yet"
  elif [ "$(cut -d' ' -f1 "${stamp}")" != "${want}" ]; then
    if [ "$(cut -d' ' -f1 "${stamp}" | cut -d- -f1)" = "$(fw_hash)" ]; then why="a different Teensy (serial $(teensy_serial))"
    else why="src/ changed since the last flash"; fi
  fi
  if [ -z "${why}" ]; then
    ok "drive Teensy: src/ unchanged since the last flash to this board ($(cut -d' ' -f2- "${stamp}")): not flashed"
    return 0
  fi
  if [ "$(echo "${cpp}" | wc -w)" != "1" ]; then
    warn "drive Teensy: src/ must hold ONE firmware .cpp (it has: ${cpp:-none}): not flashed"
    return 1
  fi
  # The upload's soft reboot (-s below) reboots the first Teensy it finds: with two on USB, perhaps the rear one,
  # which would then run the drive firmware. Only with the drive Teensy alone on USB.
  if rear_on_usb || [ "$(teensy_count)" -gt 1 ]; then
    warn "drive Teensy: $(teensy_count) Teensys on USB$(rear_on_usb && echo ', the rear one (UGV-RF-REAR) among them' || true): not flashed (${why})"
    warn "  the flash could land on the wrong one: unplug every Teensy but the drive one, then --flash"
    return 1
  fi
  if [ "${DRY}" = "1" ]; then
    step "drive Teensy: WOULD flash ${cpp}(${why})"
    return 0
  fi
  pio="$(command -v pio || echo "${HOME}/.platformio/penv/bin/pio")"
  loader="${HOME}/.platformio/packages/tool-teensy/teensy_loader_cli"
  [ -x "${pio}" ] || { warn "drive Teensy: no PlatformIO (pio): not flashed"; return 1; }
  [ -x "${loader}" ] || { warn "drive Teensy: no ${loader}: not flashed"; return 1; }
  [ -n "$(teensy_dev)" ] || teensy_in_bootloader || { warn "drive Teensy: not on USB: not flashed"; return 1; }
  if pgrep -f '[t]ool-teensy/teensy$' >/dev/null 2>&1; then
    warn "drive Teensy: the Teensy Loader app is open (PlatformIO's old upload): it can grab the Teensy in its"
    warn "  bootloader and the flash below then fails. Close its window if this one fails, then --flash --force"
  fi
  step "drive Teensy: building ${cpp}(${why})"
  if ! timeout 600 "${pio}" run -d "${FW_DIR}" -e teensy41; then
    warn "drive Teensy: the build FAILED: not flashed, it keeps the firmware it had"
    return 1
  fi
  hex="${FW_DIR}/.pio/build/teensy41/firmware.hex"
  [ -f "${hex}" ] || { warn "drive Teensy: no ${hex} after the build: not flashed"; return 1; }
  step "drive Teensy: flashing (it reboots into its bootloader by itself)"
  # -s: the soft reboot over USB (no button), -w: wait for it; the timeout ends a wait that never comes.
  if ! timeout 60 "${loader}" --mcu=TEENSY41 -w -s -v "${hex}"; then
    warn "drive Teensy: the flash FAILED (the button on the Teensy, then --flash --force): it keeps what it had"
    return 1
  fi
  local i
  for i in $(seq 30); do
    teensy_ours && break
    sleep 1
  done
  if teensy_ours; then
    mkdir -p "$(dirname "${stamp}")"     # recorded with the board's serial, read now that it is back
    echo "$(fw_want) $(date '+%Y-%m-%d %H:%M') ${cpp}(serial $(teensy_serial))" > "${stamp}"
    ok "drive Teensy: flashed ${cpp}and back as UGV-DRIVE (serial $(teensy_serial))"
  else
    warn "drive Teensy: flashed ${cpp}but no UGV-DRIVE on USB (usb_names.c in src/?): the next start flashes again"
  fi
}

# An autonomy stack: a ugv-run-* container running autonomy.sh (yours for the VLM, SAM 3, a camera are not).
stack_containers() {
  local n
  for n in $(docker ps --format '{{.Names}}' 2>/dev/null | grep '^ugv-run-' || true); do
    docker inspect -f '{{join .Args " "}}' "${n}" 2>/dev/null | grep -q 'run/system/autonomy\.sh' && echo "${n}"
  done
  return 0
}
stack_running() { [ -n "$(stack_containers)" ]; }

case "${MODE}" in
  status)
    if systemctl is-enabled --quiet "${SERVICE}" 2>/dev/null; then ok "autostart: installed (every boot)"
    else warn "autostart: not installed (sudo ${BASH_SOURCE[0]})"; fi
    if systemctl is-active --quiet "${SERVICE}" 2>/dev/null; then ok "autonomy: running (journalctl -u ${SERVICE} -f)"
    else warn "autonomy: not running from the service"; fi
    stamp="$(stamp_file)"
    if [ -f "${stamp}" ]; then step "Teensy flashed last: $(cut -d' ' -f2- "${stamp}")"
    else step "Teensy: no flash recorded by this script"; fi
    if rear_on_usb; then warn "the rear Teensy (UGV-RF-REAR) is on USB: the drive Teensy is not flashed until it is unplugged"; fi
    if teensy_in_bootloader; then warn "Teensy: in its bootloader, running nothing: --flash"
    elif [ -z "$(teensy_dev)" ]; then warn "Teensy: not on USB"
    elif ! teensy_ours; then warn "Teensy: not our firmware ($(basename "$(teensy_dev)")): the next boot (or --flash) flashes it"
    elif [ -f "${stamp}" ] && [ "$(cut -d' ' -f1 "${stamp}")" = "$(fw_want)" ]; then ok "src/ is what is on this Teensy (serial $(teensy_serial))"
    else warn "src/ is not what this script flashed last on this Teensy (serial $(teensy_serial)): the next boot (or --flash) flashes it"; fi
    if pgrep -f '[t]ool-teensy/teensy$' >/dev/null 2>&1; then
      warn "the Teensy Loader app is open: close it (it can grab the Teensy whenever it reboots)"
    fi
    if systemctl is-active --quiet ugv-gateway-switcher 2>/dev/null; then ok "Starlink/4G switcher: running (service)"
    elif pgrep -f '[g]ateway_switcher.py' >/dev/null 2>&1; then warn "Starlink/4G switcher: started by hand (gone at the next boot): ./scripts/run/system/restart.sh installs it"
    else warn "Starlink/4G switcher: not running (the app's 4G / STARLINK switch gets no answer)"; fi
    ss -ltn 2>/dev/null | grep -q ':9090 ' && ok "rosbridge :9090 listening (the app can connect)" \
      || warn "rosbridge :9090 not listening (the app shows no vehicle link)"
    exit 0 ;;
  flash)
    not_root
    if [ "${DRY}" = "0" ] && stack_running; then
      die "autonomy is running and holds the Teensy: sudo systemctl stop ${SERVICE} (or Ctrl-C it) first"
    fi
    flash_if_changed
    exit $? ;;
  run)
    not_root
    # Docker answers some seconds after boot; the Teensy enumerates on its own time.
    for _ in $(seq 90); do docker info >/dev/null 2>&1 && break; sleep 2; done
    docker info >/dev/null 2>&1 || die "docker is not answering"
    for _ in $(seq 30); do [ -n "$(teensy_dev)" ] && break; sleep 1; done
    flash_if_changed || warn "starting with the firmware the Teensy already has"
    heading "autonomy (the boot service: no windows)"
    exec env -u DISPLAY "${UGV_REPO}/scripts/run/system/autonomy.sh" --no-gui "${PASS[@]}" ;;
  remove)
    need_root
    systemctl disable --now "${SERVICE}" 2>/dev/null || true
    rm -f "${UNIT}" && systemctl daemon-reload
    [ -n "${SUDO_USER:-}" ] && sudo -u "${SUDO_USER}" "${UGV_REPO}/scripts/run/inspect/windows.sh" --uninstall || true
    ok "removed: the vehicle no longer starts at boot (./scripts/run/system/autonomy.sh by hand)"
    exit 0 ;;
esac

# ── install ─────────────────────────────────────────────────────────────────
need_root
RUN_USER="${SUDO_USER:-}"
[ -n "${RUN_USER}" ] && [ "${RUN_USER}" != "root" ] || die "run it with sudo from your own account (the service runs as you)"
id -nG "${RUN_USER}" | grep -qw docker || die "${RUN_USER} is not in the docker group"
RUN_HOME="$(getent passwd "${RUN_USER}" | cut -d: -f6)"

heading "installing ${UNIT}"
systemctl is-active --quiet "${SERVICE}" && { step "stopping the running service (it restarts with the new unit)"; systemctl stop "${SERVICE}"; }
# One stack: a hand-started autonomy.sh holds the Teensy and the ports.
if stack_running; then
  die "an autonomy stack is running ($(stack_containers | tr '\n' ' ')): Ctrl-C it first"
fi
args=""
[ "${#PASS[@]}" -gt 0 ] && args=" -- $(printf '%q ' "${PASS[@]}")"
cat > "${UNIT}" <<EOF
[Unit]
Description=UGV: the drive Teensy's firmware if it changed, then the whole autonomy stack (rosbridge :9090)
Requires=docker.service
After=docker.service network-online.target
Wants=network-online.target
StartLimitIntervalSec=600
StartLimitBurst=5

[Service]
User=${RUN_USER}
Environment=HOME=${RUN_HOME}
Environment=UGV_AUTOSTART=1
WorkingDirectory=${UGV_REPO}
ExecStart=${UGV_REPO}/scripts/setup/machine/autostart.sh --run${args}
# SIGTERM to the script alone: its trap removes the container (docker rm -f), then the rest goes.
KillMode=mixed
TimeoutStopSec=45
Restart=on-failure
RestartSec=15

[Install]
WantedBy=multi-user.target
EOF
systemctl daemon-reload
systemctl enable --now "${SERVICE}"
ok "installed: from every boot, and starting now (as ${RUN_USER})"
sudo -u "${RUN_USER}" "${UGV_REPO}/scripts/run/inspect/windows.sh" --install || warn "the windows' login entry: not installed"
step "windows:    at every desktop login; now: ./scripts/run/inspect/windows.sh"
step "follow it:  journalctl -u ${SERVICE} -f      (FAST-LIO2, the VLM: a minute or two)"
step "state:      ./scripts/setup/machine/autostart.sh --status"
step "stop/start: sudo systemctl stop ${SERVICE}  /  sudo systemctl start ${SERVICE}"
step "no more:    sudo ./scripts/setup/machine/autostart.sh --remove"
