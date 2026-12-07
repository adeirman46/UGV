# The autonomy stack

The plan's stages A–E: FAST-LIO2 + GPS → the VLM → SAM 3.1 → the semantic
elevation map → Nav2 Smac + MPPI. Each one runs on its own, and that is not a
convenience — a fault in a whole-vehicle launch has every node as a suspect.

```
  Livox MID-360 + its IMU                   IMX900 camera (front)
            │                                        │ JPEG
            ▼                                        ▼
   ┌─────────────────┐                 ┌───────────────────────────┐
   │ A  FAST-LIO2    │                 │ B  VLM (Cosmos-Reason2-8B)│ on scene change, ~4 s
   │                 │                 │    → labels + risk table  │
   └────────┬────────┘                 │ C  SAM 3.1 segments them  │ 2–3 Hz
            │ odom → base_link         │    → /ugv/semantics/risk  │
            ▼                          └─────────────┬─────────────┘
   ┌─────────────────────────┐                       │ risk image
   │ A  robot_localization   │                       ▼
   │    + GPS from the V6X   │         ┌───────────────────────────┐
   └────────┬────────────────┘         │ D  elevation_mapping_cupy │ elevation + the risk in
            │ map → odom    deskewed ─►│    → /ugv/terrain/costmap │ its semantic layer; cost =
            │               scan       └─────────────┬─────────────┘ max(geometric, semantic)
            └──────────────┬─────────────────────────┘
                           ▼
            ┌──────────────────────────┐
            │ E  Nav2 costmaps         │  the terrain layer + inflation
            │    Smac Hybrid-A*        │  global
            │    MPPI, GPU, 50 Hz      │  local, DiffDrive
            └──────────────┬───────────┘
                           ▼
                    /cmd_vel → ugv_drive → USB → RE_UGV_UART/combined → UART → the tracks
                    (the remote always wins; missions from ugv_mission: missions.md)
```

---

## Bring it up in this order

Each stage checks its own inputs and says which one is missing.

```bash
./scripts/run/module/fcu.sh --probe       # the V6X: IMU, GNSS
./scripts/run/module/lidar.sh --headless  # /livox/lidar and /livox/imu
./scripts/run/system/localization.sh      # A      ← does the TF tree resolve?
./scripts/run/module/vlm.sh               # B: the VLM server, once
./scripts/run/module/sam3.sh              # B+C    ← does the VLM name the terrain, SAM find it?
./scripts/run/system/terrain.sh --check   # D, no hardware
./scripts/run/system/semantic_terrain.sh  # A-D    ← is the terrain costmap sensible?
./scripts/run/system/navigation.sh        # E      ← does it plan?
./scripts/run/system/autonomy.sh          # all of it
```

`./scripts/run/system/autonomy.sh --check` lists what is built and what is publishing,
and stops.

---

## A — FAST-LIO2

Odometry from the LiDAR and **its own IMU**, at 100 Hz.

The IMU here is the **Livox's**, not the V6X's. It is 200 Hz and
hardware-synchronised to the scan; the V6X's is not (the plan: do not feed it
into the LIO), and using it would put a variable, unmeasured delay between the
rotation and the points it de-skews.

Publishes `odom → base_link`. **Nothing else may publish that edge.**

```bash
./scripts/setup/assets/vendor_fastlio.sh    # once
```

## A — robot_localization (GPS)

Anchors the local odometry to the earth and publishes `map → odom`.

| in | what it takes |
|---|---|
| `/odom` | FAST-LIO2 — velocities and yaw, **not** position |
| `/odometry/gps` | the GNSS, through `navsat_transform` |
| `/ugv/imu/data` | the CUAV V6X — **yaw only** |

`navsat_transform` has `broadcast_utm_transform: false`. It publishes a *topic*,
not a transform: the EKF owns `map → odom`, and a second publisher on one edge
looks like a vehicle vibrating in place rather than like a configuration error.

## B + C — VLM + SAM 3.1

Two nodes, a slow one and a fast one, as the plan has it
([semantic_navigation.md](semantic_navigation.md) has the detail):

- `vlm_node` sends a camera frame to Cosmos-Reason2-8B (the vLLM server) when
  the scene changes, and publishes its answer: each terrain label in view, a
  risk from 0 to 1, and which surface is preferred. About 4 s an answer.
- `risk_segmentation_node` gives those labels to SAM 3.1 as prompts and paints
  each mask with its risk: a per-pixel risk image, 2–3 Hz. Until the VLM's first
  answer it uses a fixed label list (water, mud, tall grass, logs, rocks,
  trunks, trail, road), so the map is never blind.

**Unlabelled ground is 0.5, not 0** — unknown, not free. It only ever adds cost.

```bash
./scripts/run/module/sam3.sh              # the same loop, live in a window, no ROS
```

## D — the semantic elevation map

**elevation_mapping_cupy** (ETH), as the plan names it, on the GPU: FAST-LIO2's
deskewed scan becomes its elevation map (20 × 20 m around the vehicle, 10 cm
cells), and the risk image is fused into its semantic (MEM) layer, projected
through TF — the camera's pose in the URDF, at the frame's own timestamp —
through the calibrated lens. Per cell: slope, step height and roughness against
the vehicle's limits give the geometric cost; the camera's risk can only add to
it; a cell with no return is unknown, not free. Published as
`/ugv/terrain/costmap` (0–99 graded, 100 lethal, −1 unknown), about 6 ms per
20 000-point scan on the GB10.

Which parts are elevation_mapping_cupy's and which are ours — the self-filter,
canopy and overhangs, and the camera projection, where its own ROS 2 code is
broken — is in
[semantic_navigation.md](semantic_navigation.md#how-the-lidar-and-the-camera-become-one-map).

```bash
./scripts/run/system/terrain.sh --check   # end to end, no hardware
./scripts/run/system/terrain.sh --test    # its tests, on the GPU
```

## E — the costmaps

One layer and inflation: `terrain_layer`, a StaticLayer on
`/ugv/terrain/costmap`. It is the only obstacle source, as the plan has it — the
LiDAR's geometry is already in it (steps, slopes, and anything between a step
and the vehicle's 2.25 m height, branches included, as lethal), and the
semantic layer can only add to it, never clear a LiDAR obstacle.

`trinary_costmap: false` keeps the grades: tall grass at 60 and a dirt trail at
10 stay different costs, so MPPI prefers the trail rather than seeing both as
free. The local costmap is the terrain map's own 20 m window; the global one
sees that window as it moves, and Smac plans through the unknown beyond it
(`allow_unknown`), replanning as the window shows what is there.

## E — Smac Hybrid-A*

A path that is **kinematically feasible**: `minimum_turning_radius: 1.2 m`.

A skid-steer *can* turn on the spot, but at speed it tears the tracks and the
ground. A finite radius makes the planner produce paths that can be driven
without stopping to pivot.

## E — MPPI

2000 trajectories, 1.5 s horizon, **50 Hz on the GPU**.

The 20 ms update is what lets it curve around an obstacle instead of stopping in
front of one. Eight critics balance staying on the path against staying away
from things; `CostCritic` has `consider_footprint: true`, so it checks the
vehicle's real 2.50 × 1.60 m rectangle rather than a circle.

Its output goes through `velocity_smoother` before `/cmd_vel` — the last thing
before the motors, bounding acceleration so a 3 m/s command does not arrive as a
step.

---

## Where the numbers come from

The vehicle's dimensions are **measured from the CAD**, not estimated:

```bash
./scripts/setup/assets/convert_cad.sh      # STEP → mesh, and prints the bbox
./scripts/run/module/model.sh --mesh       # look at it before trusting it
```

| | |
|---|---|
| length | 2.450 m |
| width | 1.587 m |
| height | 1.119 m |
| track gauge | 1.333 m |
| sprocket pitch diameter | 0.298 m |

They appear in the URDF, in Nav2's config, in the terrain map's config and in the
CAN driver's, because those cannot share a header.
[`test_geometry_consistency.py`](../ugv/tests/test_geometry_consistency.py)
asserts that the copies still agree — every check in it was wrong at some point,
and none of them produced an error at runtime.

---

## The e-stop does not go through any of this

```bash
ros2 topic pub --once /ugv/estop std_msgs/Bool "{data: true}"
```

`ugv_drive` takes it directly ("S" to the Teensy: disarm, drive back to the
remote), ahead of everything else, and the Teensy drops the DGX on its own when
commands stop arriving for 0.5 s. Nav2 crashing, the
bridge's input dying and the container being rebuilt all look identical from the
vehicle's side, and all three stop it. Behind that, the plan's layers: the V6X's
RC override and command watchdog, and the Teensy's own S.Bus failsafe.
