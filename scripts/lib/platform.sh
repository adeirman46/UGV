#!/usr/bin/env bash
# Work out which of the three target devices we are standing on.
#
#   source scripts/lib/platform.sh   -> sets UGV_PLATFORM and friends
#   scripts/lib/platform.sh          -> prints a report
#
# Every other script in this repository asks this one rather than asking the
# machine directly. That is the whole point: "which device is this?" is answered
# once, in one place, with the reasons written down — instead of four scripts
# each guessing from a different signal and disagreeing on the fourth device
# someone plugs in.
#
# Sets:
#   UGV_PLATFORM       dev | jetson | dgx
#   UGV_ARCH           x86_64 | aarch64
#   UGV_ROS_DISTRO     humble | jazzy
#   UGV_L4T_TAG        (jetson only) the tag the container must match
#   UGV_HAS_GPU        1 | 0
#   UGV_DETECT_REASON  the evidence, in words

set -uo pipefail

UGV_ARCH="$(uname -m)"
UGV_PLATFORM="dev"
UGV_ROS_DISTRO="humble"
UGV_L4T_TAG=""
UGV_HAS_GPU=0
UGV_DETECT_REASON=""

_dt_model() {
  # The device tree is the authoritative answer on an SoC, and it is readable
  # without root, without nvidia-smi and before any driver has loaded.
  # The redirect itself fails noisily on a machine with no device tree (every
  # x86 laptop), so the file is tested before it is opened.
  [ -r /proc/device-tree/model ] || return 0
  tr -d '\0' < /proc/device-tree/model 2>/dev/null || true
}

# ── Jetson ───────────────────────────────────────────────────────────────────
# /etc/nv_tegra_release is written by the L4T BSP and exists on every JetPack
# install. It is a stronger signal than the model string, which varies by
# carrier board.
if [ -f /etc/nv_tegra_release ]; then
  UGV_PLATFORM="jetson"
  UGV_ROS_DISTRO="humble"
  UGV_HAS_GPU=1

  # "# R35 (release), REVISION: 4.1, ..."  ->  r35.4.1
  _rel="$(sed -n 's/^# R\([0-9]*\).*REVISION: \([0-9.]*\).*/r\1.\2/p' /etc/nv_tegra_release | head -1)"
  UGV_L4T_TAG="${_rel:-r35.4.1}"
  UGV_DETECT_REASON="/etc/nv_tegra_release says L4T ${UGV_L4T_TAG}"

elif _m="$(_dt_model)"; [ -n "${_m}" ] && echo "${_m}" | grep -qi "jetson"; then
  UGV_PLATFORM="jetson"
  UGV_ROS_DISTRO="humble"
  UGV_HAS_GPU=1
  UGV_L4T_TAG="r35.4.1"
  UGV_DETECT_REASON="device-tree model is '${_m}' (L4T tag not readable — assuming ${UGV_L4T_TAG})"

# ── DGX Spark ────────────────────────────────────────────────────────────────
# GB10 Grace Blackwell, arm64, DGX OS 7 on an Ubuntu 24.04 base.
elif _m="$(_dt_model)"; [ -n "${_m}" ] && echo "${_m}" | grep -qiE "dgx|gb10"; then
  UGV_PLATFORM="dgx"
  UGV_ROS_DISTRO="jazzy"
  UGV_HAS_GPU=1
  UGV_DETECT_REASON="device-tree model is '${_m}'"

elif [ "${UGV_ARCH}" = "aarch64" ] && grep -qi "^ID=.*ubuntu" /etc/os-release 2>/dev/null \
     && grep -q 'VERSION_ID="24' /etc/os-release 2>/dev/null \
     && command -v nvidia-smi >/dev/null 2>&1; then
  # arm64 + Ubuntu 24.04 + an NVIDIA GPU and NOT a Jetson (checked above) is a
  # Grace-class machine. Not proof, so it says so.
  UGV_PLATFORM="dgx"
  UGV_ROS_DISTRO="jazzy"
  UGV_HAS_GPU=1
  UGV_DETECT_REASON="arm64 + Ubuntu 24.04 + an NVIDIA GPU, and not a Jetson"

# ── Development machine ──────────────────────────────────────────────────────
else
  UGV_PLATFORM="dev"
  UGV_ROS_DISTRO="humble"
  _os="$(. /etc/os-release 2>/dev/null && echo "${PRETTY_NAME:-unknown}")"
  UGV_DETECT_REASON="${UGV_ARCH} running ${_os} — treating as a development machine"
  if command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi -L >/dev/null 2>&1; then
    UGV_HAS_GPU=1
  fi
fi

export UGV_PLATFORM UGV_ARCH UGV_ROS_DISTRO UGV_L4T_TAG UGV_HAS_GPU UGV_DETECT_REASON

# Run directly (not sourced): print the report.
if [ "${BASH_SOURCE[0]}" = "${0}" ]; then
  printf 'platform    %s\n' "${UGV_PLATFORM}"
  printf 'reason      %s\n' "${UGV_DETECT_REASON}"
  printf 'arch        %s\n' "${UGV_ARCH}"
  printf 'ros distro  %s\n' "${UGV_ROS_DISTRO}"
  [ -n "${UGV_L4T_TAG}" ] && printf 'l4t tag     %s\n' "${UGV_L4T_TAG}" || true
  printf 'gpu         %s\n' "$([ "${UGV_HAS_GPU}" = "1" ] && echo yes || echo no)"
fi
