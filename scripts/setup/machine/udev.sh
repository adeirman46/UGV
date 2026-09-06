#!/usr/bin/env bash
# Give every device a stable name, so a renumbered port cannot break the vehicle.
#
#   sudo scripts/setup/machine/udev.sh
#   scripts/setup/machine/udev.sh --list      what is plugged in, and where (no sudo)
#
# Run this ON THE HOST, once per machine. It is the difference between
#
#     device: /dev/ttyACM0        # ...until a second USB serial device appears,
#                                 # or the vehicle reboots in a different order
#     device: /dev/ugv_mcu        # the board, whatever number the kernel gave it
#
# and between "the vehicle came up" and "the vehicle came up unless the camera
# enumerated first". On a machine with one board today and two tomorrow, this is
# the thing that stops working silently.
# --help BEFORE the root check: reading the documentation does not need
# privileges, and being told "run this with sudo" when you asked what it does is
# the wrong answer to the question.
case "${1:-}" in
  -h|--help) sed -n '2,15p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

set -euo pipefail

# ── --list: what is plugged in, and into which port ─────────────────────────
#
# Needs no root, and it is the first thing to run: assigning `front` to a camera
# means knowing which physical socket it is in.
if [ "${1:-}" = "--list" ]; then
  echo "SERIAL"
  for d in /dev/ttyACM* /dev/ttyUSB*; do
    [ -e "${d}" ] || continue
    eval "$(udevadm info -q property --export -n "${d}" 2>/dev/null | \
            grep -E '^(ID_VENDOR_ID|ID_MODEL_ID|ID_SERIAL_SHORT|ID_PATH)=')"
    printf "  %-14s %s:%s  serial %-24s %s\n" "${d}" \
      "${ID_VENDOR_ID:-?}" "${ID_MODEL_ID:-?}" "${ID_SERIAL_SHORT:-none}" "${ID_PATH:-?}"
    unset ID_VENDOR_ID ID_MODEL_ID ID_SERIAL_SHORT ID_PATH
  done
  echo
  echo "CAMERAS   (only nodes that can capture; a UVC webcam also makes a metadata one)"
  for d in /dev/video*; do
    [ -e "${d}" ] || continue
    eval "$(udevadm info -q property --export -n "${d}" 2>/dev/null | \
            grep -E '^(ID_V4L_CAPABILITIES|ID_V4L_PRODUCT|ID_PATH|ID_SERIAL_SHORT)=')"
    case "${ID_V4L_CAPABILITIES:-}" in
      *:capture:*) kind="capture" ;;
      *)           kind="metadata" ;;
    esac
    printf "  %-14s %-9s %-34s %s\n" "${d}" "${kind}" \
      "${ID_V4L_PRODUCT:-?}" "${ID_PATH:-?}"
    unset ID_V4L_CAPABILITIES ID_V4L_PRODUCT ID_PATH ID_SERIAL_SHORT
  done
  echo
  echo "SYMLINKS this script has already made"
  ls -l /dev/ugv_* 2>/dev/null | sed 's/^/  /' || echo "  none yet"
  exit 0
fi

if [ "$(id -u)" != "0" ]; then
  echo "run with sudo   (or --list, which needs none)" >&2
  exit 1
fi

RULES=/etc/udev/rules.d/99-ugv.rules

cat > "${RULES}" <<'RULE'
# UGV low-level board — ST Nucleo over its on-board ST-LINK virtual COM port.
#
# Vendor 0483 is STMicroelectronics. The product id identifies the ST-LINK
# GENERATION, not the MCU, and it differs across Nucleo revisions — matching only
# one is the reason a rule like this "stops working" when a second board arrives:
#
#   374b   ST-LINK/V2-1   older Nucleo-64
#   374e   ST-LINK/V3E    NUCLEO-G474RE and other recent Nucleo-64  <- this one
#   374f   ST-LINK/V3S
#   3752   ST-LINK/V3 (no MSD)
#   3753   ST-LINK/V3 (dual VCP)
#   3754   ST-LINK/V3 (no bridge)
#
# All of them are listed so any board in the family works — which is what you
# want for a spare at three in the morning.
SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", \
  ATTRS{idProduct}=="374b|374e|374f|3752|3753|3754", \
  SYMLINK+="ugv_mcu", MODE="0660", GROUP="dialout"

# Two vehicles from one computer? Give each board its own name by serial:
#
#   udevadm info -a -n /dev/ttyACM0 | grep '{serial}'
#   SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{serial}=="0041002D...", \
#     SYMLINK+="ugv_mcu_rover1", MODE="0660", GROUP="dialout"

# Yahboom MRA02 and other CH340-bridged sensors, when read directly by the host
# rather than through the MCU.
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", \
  SYMLINK+="ugv_ch340", MODE="0660", GROUP="dialout"

# CP2102 and FT232 adapters — a second MCU, a CAN dongle, a GNSS receiver read
# directly. Named by SERIAL, because two identical adapters are the normal case
# and idVendor:idProduct cannot tell them apart.
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", \
  SYMLINK+="ugv_usbserial_$attr{serial}", MODE="0660", GROUP="dialout"
SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6001", \
  SYMLINK+="ugv_usbserial_$attr{serial}", MODE="0660", GROUP="dialout"

# ── Cameras ─────────────────────────────────────────────────────────────────
#
# TWO traps, and both bite silently.
#
# 1. A UVC webcam registers TWO /dev/video nodes: one that captures and one that
#    carries metadata. They look identical in `ls`, and opening the metadata one
#    fails with exactly the message a missing camera gives. ID_V4L_CAPABILITIES
#    is what separates them, so every rule below tests it.
#
# 2. Cheap cameras share a serial — this machine's reports "0001" — so four
#    identical ones cannot be told apart by serial at all. What IS stable is the
#    USB PORT: "the camera in this socket is the front one". Move the plug and
#    the name moves with the socket, which is the behaviour you want on a
#    vehicle where cameras get swapped and sockets do not.
#
# Every capture node gets a name derived from its port, always:
SUBSYSTEM=="video4linux", ENV{ID_V4L_CAPABILITIES}=="*:capture:*", \
  SYMLINK+="ugv_cam_$env{ID_PATH}", MODE="0660", GROUP="video"

# And the four positions, by port. FILL THESE IN once the cameras are mounted:
#
#   scripts/setup/machine/udev.sh --list      # read the ID_PATH of each
#
# then replace the paths below and re-run this script. Until then the generic
# rule above still gives every camera a stable name.
#
# SUBSYSTEM=="video4linux", ENV{ID_V4L_CAPABILITIES}=="*:capture:*", \
#   ENV{ID_PATH}=="pci-0000:36:00.3-usb-0:4:1.0", \
#   SYMLINK+="ugv_cam_front", MODE="0660", GROUP="video"
# SUBSYSTEM=="video4linux", ENV{ID_V4L_CAPABILITIES}=="*:capture:*", \
#   ENV{ID_PATH}=="<left camera port>",  SYMLINK+="ugv_cam_left",  MODE="0660", GROUP="video"
# SUBSYSTEM=="video4linux", ENV{ID_V4L_CAPABILITIES}=="*:capture:*", \
#   ENV{ID_PATH}=="<right camera port>", SYMLINK+="ugv_cam_right", MODE="0660", GROUP="video"
# SUBSYSTEM=="video4linux", ENV{ID_V4L_CAPABILITIES}=="*:capture:*", \
#   ENV{ID_PATH}=="<rear camera port>",  SYMLINK+="ugv_cam_rear",  MODE="0660", GROUP="video"
RULE

udevadm control --reload-rules
udevadm trigger --subsystem-match=tty
udevadm trigger --subsystem-match=video4linux

echo "installed ${RULES}"
echo

# brltty — the braille display daemon — claims CH340 devices on sight and holds
# them through usbfs, so no serial node is ever created and the sensor looks
# dead. It is installed by default on Ubuntu desktop and this is the single most
# common cause of a CH340 sensor that "does not work on Ubuntu".
if out_matches 'brltty-udev' systemctl list-unit-files; then
  echo "NOTE: brltty is installed. It claims CH340 devices and will make one"
  echo "      disappear. Unless you use a braille display:"
  echo "        sudo systemctl mask brltty-udev.service && sudo pkill brltty"
  echo
fi

for u in ${SUDO_USER:-}; do
  if ! id -nG "${u}" | grep -qw dialout; then
    echo "NOTE: ${u} is not in the 'dialout' group and cannot open the board."
    echo "        sudo usermod -aG dialout ${u}"
    echo "      Then log out and back in — group changes need a new session."
  fi
done

for u in ${SUDO_USER:-}; do
  if ! id -nG "${u}" | grep -qw video; then
    echo "NOTE: ${u} is not in the 'video' group and cannot open a camera."
    echo "        sudo usermod -aG video ${u}"
  fi
done

echo "check what you have now:"
echo "    ls -l /dev/ugv_*"
echo "    scripts/setup/machine/udev.sh --list"

# ── Loopback multicast ───────────────────────────────────────────────────────
# ROS 2 discovers nodes over multicast. `lo` ships WITHOUT the MULTICAST flag on
# this distribution, so two processes on one machine never find each other — no
# error on either side, from each it simply looks as though the other was never
# started. `ip link set lo multicast on` fixes it and is undone by the next
# reboot, which is how a vehicle that worked yesterday comes back broken.
#
# The unicast fallback in scripts/lib/common.sh exists for machines where this
# cannot be set, but it is worse: it replaces the default locator set and sweeps
# only the first few participant indices, so on a busy graph the later nodes are
# never found. Multicast is the path to keep working.
step "making loopback multicast survive a reboot"
cat > /etc/systemd/system/ugv-loopback-multicast.service <<'UNIT'
[Unit]
Description=Enable multicast on loopback (ROS 2 discovery)
After=network-pre.target
Before=network.target

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/sbin/ip link set lo multicast on

[Install]
WantedBy=multi-user.target
UNIT
systemctl daemon-reload 2>/dev/null || true
if systemctl enable --now ugv-loopback-multicast.service 2>/dev/null; then
  ok "loopback multicast is on, and comes back after a reboot"
else
  warn "could not install the unit — run this after each boot:"
  step "  sudo ip link set lo multicast on"
fi
