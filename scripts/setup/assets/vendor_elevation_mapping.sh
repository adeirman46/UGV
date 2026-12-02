#!/usr/bin/env bash
# Fetch elevation_mapping_cupy — Stage D of the plan, the semantic elevation map.
#
#   ./scripts/setup/assets/vendor_elevation_mapping.sh
#   ./scripts/ugv.sh image        # CuPy (docker/deps/install_elevation_mapping.sh)
#   ./scripts/ugv.sh build
#
# Pinned in ugv/src/high_level/mapping/vendor/elevation_mapping.repos (which
# says why that branch) and cloned next to it. ugv_terrain imports its map as a
# library; only two of its packages are built: elevation_map_msgs and
# elevation_mapping_cupy. Its plane_segmentation packages (CGAL, a different
# job) get a COLCON_IGNORE.
#
# Also fetches the CuPy wheel the image needs into docker/wheels/, in parallel
# byte ranges: 66 MB through pip's single connection takes many minutes on the
# vehicle's 4G link and starts over on every drop.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

case "${1:-}" in
  -h|--help) sed -n '2,17p' "${BASH_SOURCE[0]}" | sed 's/^# \?//' ; exit 0 ;;
esac

not_root
need_cmd git "install git"
need_cmd curl "install curl"

VENDOR="${UGV_PROJECT}/src/high_level/mapping/vendor"
REPOS="${VENDOR}/elevation_mapping.repos"
[ -f "${REPOS}" ] || die "missing ${REPOS}"
URL="$(grep -E '^\s+url:' "${REPOS}" | head -1 | sed 's/.*url: *//')"
PIN="$(grep -E '^\s+version:' "${REPOS}" | head -1 | sed 's/.*version: *//')"
DIR="${VENDOR}/elevation_mapping_cupy"

heading "elevation_mapping_cupy"
if [ ! -d "${DIR}/.git" ]; then
  step "cloning at ${PIN:0:8}"
  mkdir -p "${DIR}"
  git -C "${DIR}" init -q
  git -C "${DIR}" remote add origin "${URL}"
fi
if [ "$(git -C "${DIR}" rev-parse HEAD 2>/dev/null || true)" != "${PIN}" ]; then
  # A shallow fetch of exactly the pinned commit: the repository's history is
  # not needed, and on this link every megabyte counts.
  git -C "${DIR}" fetch -q --depth 1 origin "${PIN}" || die "cannot fetch ${PIN}"
  git -C "${DIR}" checkout -q --detach FETCH_HEAD || die "cannot check out ${PIN}"
fi
ok "elevation_mapping_cupy at ${PIN:0:8}"

if [ -d "${DIR}/plane_segmentation" ] && [ ! -f "${DIR}/plane_segmentation/COLCON_IGNORE" ]; then
  printf '%s\n' 'Not built: ugv_terrain uses elevation_mapping_cupy only.' \
    > "${DIR}/plane_segmentation/COLCON_IGNORE"
  ok "COLCON_IGNORE placed in plane_segmentation"
fi

# ── The CuPy wheel, for the image ───────────────────────────────────────────
WHEELS="${UGV_REPO}/docker/wheels"
WHL="cupy_cuda13x-13.6.0-cp312-cp312-manylinux2014_aarch64.whl"
WURL="https://files.pythonhosted.org/packages/55/73/68a35a4c027be4c24844585441176635d814ada7d1330c771e410bad9816/${WHL}"
WSHA="a3bb49fb023757bfaf0b82c5a1740739a2108ea46d944d699bcff92963c7b87f"
WSIZE=66330291
have_wheel() { [ -f "${WHEELS}/${WHL}" ] && echo "${WSHA}  ${WHEELS}/${WHL}" | sha256sum -c --quiet 2>/dev/null; }

if [ "$(uname -m)" != "aarch64" ]; then
  step "not aarch64: the image build lets pip choose CuPy's wheel"
elif have_wheel; then
  ok "CuPy wheel already in docker/wheels"
else
  heading "CuPy 13.6.0 for CUDA 13 (66 MB, 8 ranges)"
  mkdir -p "${WHEELS}/parts"
  N=8; CH=$(( (WSIZE + N - 1) / N ))
  for _try in 1 2 3 4 5 6; do
    pids=()
    for i in $(seq 0 $((N - 1))); do
      s=$(( i * CH )); e=$(( s + CH - 1 )); [ "${e}" -ge "${WSIZE}" ] && e=$(( WSIZE - 1 ))
      part="${WHEELS}/parts/${i}"; have=$(stat -c %s "${part}" 2>/dev/null || echo 0)
      [ "${have}" -ge $(( e - s + 1 )) ] && continue
      curl -s --max-time 900 -r "$(( s + have ))-${e}" "${WURL}" >> "${part}" & pids+=($!)
    done
    for p in "${pids[@]}"; do wait "${p}" || true; done
    done_parts=0
    for i in $(seq 0 $((N - 1))); do
      s=$(( i * CH )); e=$(( s + CH - 1 )); [ "${e}" -ge "${WSIZE}" ] && e=$(( WSIZE - 1 ))
      [ "$(stat -c %s "${WHEELS}/parts/${i}" 2>/dev/null || echo 0)" -eq $(( e - s + 1 )) ] \
        && done_parts=$(( done_parts + 1 ))
    done
    [ "${done_parts}" -eq "${N}" ] && break
    warn "${done_parts}/${N} ranges complete — resuming"
  done
  for i in $(seq 0 $((N - 1))); do cat "${WHEELS}/parts/${i}"; done > "${WHEELS}/${WHL}"
  rm -rf "${WHEELS}/parts"
  have_wheel || { rm -f "${WHEELS}/${WHL}"; die "the CuPy wheel failed its checksum; run this again"; }
  ok "docker/wheels/${WHL}"
fi

heading "next"
step "./scripts/ugv.sh image     # bakes CuPy into ugv:dgx (from docker/wheels)"
step "./scripts/ugv.sh build"
step "./scripts/run/system/terrain.sh --check"
