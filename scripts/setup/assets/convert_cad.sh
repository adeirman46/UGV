#!/usr/bin/env bash
# Turn the vehicle's CAD into a mesh the URDF can draw.
#
#   ./scripts/setup/assets/convert_cad.sh                          uses cad/ugv_pindad.step
#   ./scripts/setup/assets/convert_cad.sh path/to/model.step
#   ./scripts/setup/assets/convert_cad.sh model.step --deflection 8
#   ./scripts/setup/assets/convert_cad.sh model.step --min-volume 500   fewer small parts
#   ./scripts/setup/assets/convert_cad.sh model.step --all-parts        every bolt
#
# STEP in, STL out, into ugv_description/meshes/base_link.stl.
#
# ── What it does to the geometry, and why ───────────────────────────────────
#
# SolidWorks exports with Y UP. ROS is REP-103: X forward, Y left, Z up. So the
# mesh is ROTATED — rpy (pi/2, 0, pi/2) — and the origin is moved to the middle
# of the vehicle at the height of the sprocket axis, which is where base_link is.
#
# BOTH ARE BAKED INTO THE MESH, not written as a transform in the URDF. The mesh
# then IS the link frame, which is what anyone opening the URDF expects; a visual
# origin carrying a 90-degree rotation is the kind of thing that gets "tidied
# away" by the next person and silently turns the vehicle sideways.
#
# ── Parasolid will not work ─────────────────────────────────────────────────
#
# `.x_t` is Parasolid, a proprietary kernel. Nothing open-source reads it — not
# FreeCAD, not assimp, not this. Export STEP from SolidWorks:
#
#     File -> Save As -> STEP AP214 (*.step)
#
# ── Checking it ─────────────────────────────────────────────────────────────
#
#     ros2 launch ugv_description display.launch.py use_meshes:=true
#
# Look at the SCALE first. A model exported in millimetres and not converted is
# 1000x too big, which is obvious; one exported in inches is 39x too big, which
# is not.
# ── Load the shared library ─────────────────────────────────────────────────
_ugv_lib="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/lib/common.sh"
# shellcheck source=../lib/common.sh
source "${_ugv_lib}" || { echo "ugv: cannot load ${_ugv_lib}" >&2; exit 1; }
command -v die >/dev/null 2>&1 || { echo "ugv: ${_ugv_lib} loaded but is not ours" >&2; exit 1; }

not_root

# 0, not 200. The committed mesh is the UNFILTERED one, and that is deliberate:
# at 200 cm3 the Livox MID-360 is dropped — it is right on the line — and so is
# the mast, which is an assembly of small parts rather than one solid. A viewer
# that silently omits the sensors is worse than no viewer, because it is the
# sensors you opened it to check.
SRC=""; DEFLECTION=8.0; MIN_VOLUME=0
while [ $# -gt 0 ]; do
  case "${1}" in
    --deflection) DEFLECTION="${2:?--deflection needs mm}"; shift ;;
    --min-volume) MIN_VOLUME="${2:?--min-volume needs cm3}"; shift ;;
    --all-parts)  MIN_VOLUME=0 ;;
    -h|--help)    sed -n '2,36p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    -*)           die "unknown option: ${1}" ;;
    *)            SRC="${1}" ;;
  esac
  shift
done

[ -n "${SRC}" ] || SRC="${UGV_REPO}/cad/ugv_pindad.step"
[ -f "${SRC}" ] || die "no such file: ${SRC}
       Export STEP from SolidWorks:  File -> Save As -> STEP AP214"

case "${SRC,,}" in
  *.x_t|*.xt)
    die "${SRC} is PARASOLID, and no open-source tool reads it.
       Export STEP instead:  File -> Save As -> STEP AP214 (*.step)" ;;
esac

VENV="${UGV_REPO}/.cadenv"
if [ ! -x "${VENV}/bin/python" ]; then
  heading "installing the tessellator (once, ~200 MB)"
  step "OpenCASCADE via cadquery-ocp — the kernel CAD viewers use"
  python3 -m venv "${VENV}" || die "could not create ${VENV}"
  "${VENV}/bin/pip" install --quiet --disable-pip-version-check \
    cadquery-ocp numpy || die "install failed — no network?"
  ok "installed into ${VENV}"
fi

OUT="${UGV_PROJECT}/src/high_level/description/ugv_description/meshes/base_link.stl"
mkdir -p "$(dirname "${OUT}")"

heading "$(basename "${SRC}") -> $(basename "${OUT}")"
step "deflection ${DEFLECTION} mm, solids under ${MIN_VOLUME} cm3 dropped"
step "a VISUAL — the collision geometry is a box in the URDF"

exec "${VENV}/bin/python" \
  "${UGV_PROJECT}/tools/cad/step_to_urdf_mesh.py" "${SRC}" "${OUT}" "${DEFLECTION}" "${MIN_VOLUME}"
