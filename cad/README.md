# CAD

`ugv_pindad.step` — the vehicle as drawn, 68 MB, **not in git**.

## What it is for

Two things, and only one of them is cosmetic.

**The mesh.** `scripts/setup/assets/convert_cad.sh` turns it into
`ugv_description/meshes/base_link.stl`, which is what RViz draws. Purely
visual — delete it and the vehicle still drives.

**The measurements.** This is the reason the file is kept. The URDF's
`<origin>` values say where each sensor physically sits, and those numbers are
worth exactly as much as whatever they were measured off:

| Frame | URDF says |
|---|---|
| `livox_frame` | 0.70 m forward, hull height + 0.10 m |
| `front_camera_optical_frame` | pitched 0.2094 rad = 12° down |
| `imu_link` | 0.15 m above `base_link` |
| `gnss_link` | 0.80 m **behind** centre |

That last row is not a detail. A tracked vehicle turns in place constantly, and
during a pure rotation the GNSS antenna traces a circle of 0.80 m radius while
`base_link` does not move at all. The EKF only knows to subtract that because
`robot_state_publisher` publishes `base_link -> gnss_link` from the URDF. Get
the lever arm wrong by 10 cm and every turn injects 10 cm of position error,
systematically, in a direction that looks plausible.

So the STEP is the measuring instrument. Verify the URDF against it — or
against a tape measure on the actual vehicle — before trusting a fused
position.

## Why it is gitignored

68 MB, and it changes as a binary blob. `.gitignore` carries `*.step`/`*.STEP`;
keep the file here, back it up somewhere that is not a git remote.

## Regenerating the mesh

    ./scripts/setup/assets/convert_cad.sh
    ./scripts/setup/assets/convert_cad.sh --deflection 8      coarser, smaller STL
    ./scripts/setup/assets/convert_cad.sh --all-parts         every bolt
