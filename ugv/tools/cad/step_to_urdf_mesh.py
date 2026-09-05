#!/usr/bin/env python3
"""STEP -> a mesh in the URDF's link frame.

    step_to_urdf_mesh.py in.step out.stl [deflection_mm]

Three things happen, and all three are baked into the output so the URDF's
visual origin stays identity:

  1. TESSELLATION.  BRepMesh_IncrementalMesh, OpenCASCADE's own — it triangulates
     each face from its parametric surface, so cylinders and tori are the easy
     case rather than the one a general-purpose mesher chokes on.

  2. AXES.  SolidWorks exports Y UP. ROS is REP-103: X forward, Y left, Z up.
     The rotation is (x, y, z)_cad -> (z, x, y)_ros, which is rpy
     (pi/2, 0, pi/2) and has determinant +1 — a rotation, not a mirror.

  3. ORIGIN.  Moved to the middle of the vehicle in X and Y, and to the height of
     the sprocket axis in Z, because that is where `base_link` is.

Millimetres are LEFT AS THEY ARE. The URDF scales by 0.001, which keeps the unit
conversion visible in the file a reader is already looking at rather than hidden
in whatever produced the mesh.
"""

import sys
import time

import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRep import BRep_Builder
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader
from OCP.StlAPI import StlAPI_Writer
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS, TopoDS_Compound

#: Sprocket pitch diameter, millimetres. base_link sits on its axis, which is
#: half of this above the ground. MUST match ugv.urdf.xacro's sprocket_diameter.
SPROCKET_DIAMETER_MM = 298.0


def main():
    src, dst = sys.argv[1], sys.argv[2]
    deflection = float(sys.argv[3]) if len(sys.argv) > 3 else 8.0
    min_volume_cm3 = float(sys.argv[4]) if len(sys.argv) > 4 else 200.0

    t0 = time.monotonic()
    reader = STEPControl_Reader()
    if reader.ReadFile(src) != IFSelect_RetDone:
        sys.exit(f"   ✗ could not read {src}")
    reader.TransferRoots()
    shape = reader.OneShape()
    print(f"   • read in {time.monotonic() - t0:.1f} s")

    shape = _keep_large_solids(shape, min_volume_cm3)

    # SOLIDS ONLY. The whole-shape bounding box includes construction surfaces —
    # on this model they reach 634 mm above the highest real part, which made the
    # vehicle look 1.75 m tall instead of 1.12 m. Nothing flagged it; the number
    # was simply wrong, and it went into the URDF.
    box = Bnd_Box()
    exp = TopExp_Explorer(shape, TopAbs_SOLID)
    solids = 0
    while exp.More():
        BRepBndLib.Add_s(TopoDS.Solid_s(exp.Current()), box)
        solids += 1
        exp.Next()
    if solids == 0:
        BRepBndLib.Add_s(shape, box)
    x0, y0, z0, x1, y1, z1 = box.Get()
    print(f"   • {solids} solids")
    print(f"   • CAD bbox mm   X {x1-x0:7.1f}   Y {y1-y0:7.1f}   Z {z1-z0:7.1f}")

    BRepMesh_IncrementalMesh(shape, deflection, False, 0.6, True)
    tmp = dst + ".raw"
    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    writer.Write(shape, tmp)

    tri = _read_binary_stl(tmp)
    print(f"   • {len(tri):,} triangles")

    # ── Axes ────────────────────────────────────────────────────────────────
    # (x, y, z)_cad -> (z, x, y)_ros. Verified by looking at the model: the row
    # of road wheels appears in the CAD's Y-Z plane, which makes Z the length.
    v = tri.reshape(-1, 3)
    v = np.stack([v[:, 2], v[:, 0], v[:, 1]], axis=1)

    # ── Origin ──────────────────────────────────────────────────────────────
    lo, hi = v.min(axis=0), v.max(axis=0)
    centre_x = (lo[0] + hi[0]) / 2.0
    centre_y = (lo[1] + hi[1]) / 2.0
    # Z: the ground is the LOWEST point of the model — the bottom of the tracks.
    # base_link is the sprocket axis, half a sprocket above that.
    ground_z = lo[2]
    v -= np.array([centre_x, centre_y, ground_z + SPROCKET_DIAMETER_MM / 2.0])

    lo2, hi2 = v.min(axis=0), v.max(axis=0)
    print(f"   • ROS bbox mm   X {hi2[0]-lo2[0]:7.1f} (length)"
          f"   Y {hi2[1]-lo2[1]:7.1f} (width)   Z {hi2[2]-lo2[2]:7.1f} (height)")
    print(f"   • base_link is {-lo2[2]:.1f} mm above the lowest point")

    _write_binary_stl(dst, v.reshape(-1, 3, 3).astype(np.float32))
    import os
    os.remove(tmp)
    print(f"   ✓ {dst}  ({os.path.getsize(dst) / 1e6:.1f} MB)")
    print()
    print("   look at it:")
    print("       ros2 launch ugv_description display.launch.py use_meshes:=true")


def _keep_large_solids(shape, min_volume_cm3):
    """Drop the small parts.

    An assembly like this is mostly FASTENERS — every bolt, washer and rivet is
    a solid, each needs a few hundred triangles for its thread and chamfers, and
    together they are most of the mesh and none of the silhouette.

    Dropping them is what takes a 39 MB visual down to something rviz can open
    without stalling. It is a VISUAL: the collision geometry is a box in the
    URDF, so nothing that matters for planning is thrown away here.
    """
    if min_volume_cm3 <= 0:
        return shape

    builder = BRep_Builder()
    comp = TopoDS_Compound()
    builder.MakeCompound(comp)

    kept = dropped = 0
    exp = TopExp_Explorer(shape, TopAbs_SOLID)
    while exp.More():
        solid = TopoDS.Solid_s(exp.Current())
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(solid, props)
        # OCC works in the file's units — millimetres here, so mm^3 / 1000 = cm^3.
        if abs(props.Mass()) / 1000.0 >= min_volume_cm3:
            builder.Add(comp, solid)
            kept += 1
        else:
            dropped += 1
        exp.Next()

    print(f"   • kept {kept} solids, dropped {dropped} below {min_volume_cm3:g} cm3")
    return comp if kept else shape


def _read_binary_stl(path):
    """Vertices as [n, 3, 3] float32, in millimetres.

    Written out rather than pulled from numpy-stl: the format is 84 bytes of
    header and then a fixed 50-byte record per triangle, and a dependency for
    that is a dependency that can be missing on the machine doing the export.
    """
    with open(path, "rb") as f:
        f.seek(80)
        (count,) = np.frombuffer(f.read(4), np.uint32)
        raw = np.frombuffer(f.read(count * 50), np.uint8).reshape(count, 50)
    # bytes 12..48 are the three vertices; 0..12 is the normal, 48..50 the
    # attribute count. The normals are recomputed by every consumer anyway.
    return raw[:, 12:48].copy().view(np.float32).reshape(count, 3, 3)


def _write_binary_stl(path, tri):
    count = len(tri)
    # Normals left at zero. Every renderer recomputes them from the winding, and
    # a normal that disagrees with the winding is worse than none.
    rec = np.zeros((count, 50), np.uint8)
    rec[:, 12:48] = tri.reshape(count, 9).astype(np.float32).view(np.uint8)
    with open(path, "wb") as f:
        f.write(b"ugv_description generated from STEP".ljust(80, b"\0"))
        f.write(np.uint32(count).tobytes())
        f.write(rec.tobytes())


if __name__ == "__main__":
    main()
