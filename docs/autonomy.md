# The autonomy stack

Eight stages — the plan's pipeline, camera → VLM → SAM 3.1 → semantic elevation
map → MPPI. Each one runs on its own, and that is not a convenience — a fault
in an eight-stage launch has eight suspects.

```
  Livox MID-360 + its IMU                   IMX900 camera (front)
            │                                        │ JPEG
            ▼                                        ▼
   ┌─────────────────┐                 ┌───────────────────────────┐
   │ 1  FAST-LIO2    │                 │ 4  VLM (Cosmos-Reason2-8B)│ on scene change, ~4 s
   │    100 Hz       │                 │    → labels + risk table  │
   └────────┬────────┘                 │    SAM 3.1 segments them  │ 2–3 Hz
            │ odom → base_link         │    → /ugv/semantics/risk  │
            ▼                          └─────────────┬─────────────┘
   ┌─────────────────────────┐                       │ risk image
   │ 2  robot_localization   │                       ▼
   │    + GNSS + V6X yaw     │         ┌───────────────────────────┐
   └────────┬────────────────┘         │ 5  terrain map            │ elevation, slope,
            │ map → odom    deskewed ─►│    → /ugv/terrain/costmap │ step + that risk
            ▼               scan       └─────────────┬─────────────┘
   ┌─────────────────────────┐                       │
   │ 3  STVL voxel layer     │                       │
   └────────┬────────────────┘                       │
            └──────────────┬─────────────────────────┘
                           ▼
            ┌──────────────────────────┐
            │ 6  Nav2 costmap 2-D      │  logical MAX
            └──────────────┬───────────┘
                           ▼
            ┌──────────────────────────┐
            │ 7  Smac Hybrid-A*        │
            └──────────────┬───────────┘
                           ▼
            ┌──────────────────────────┐
            │ 8  MPPI, GPU, 50 Hz      │
            └──────────────┬───────────┘
                           ▼
                    /cmd_vel → ugv_gcs_bridge → the Teensy
```

---

## Bring it up in this order

Each stage checks its own inputs and says which one is missing.

```bash
./scripts/run/module/fcu.sh --probe       # the V6X: IMU, GNSS
./scripts/run/module/lidar.sh --headless  # /livox/lidar and /livox/imu
./scripts/run/system/localization.sh      # 1, 2   ← does the TF tree resolve?
./scripts/run/module/vlm.sh               # the VLM server, once
./scripts/run/module/sam3.sh              # 4      ← does the VLM name the terrain, SAM find it?
./scripts/run/system/semantic_terrain.sh  # 4, 5   ← is the terrain costmap sensible?
./scripts/run/system/navigation.sh        # 3, 6, 7, 8     ← does it plan?
./scripts/run/system/autonomy.sh          # all of it
```

`./scripts/run/system/autonomy.sh --check` lists what is built and what is publishing,
and stops.

---

## 1 — FAST-LIO2

Odometry from the LiDAR and **its own IMU**, at 100 Hz.

The IMU here is the **Livox's**, not the MRA02 on the MCU. It is 200 Hz and
hardware-synchronised to the scan; the MRA02 is 25 Hz across a UART through a
bridge, and using it would put a variable, unmeasured delay between the rotation
and the points it de-skews.

Publishes `odom → base_link`. **Nothing else may publish that edge.**

```bash
./scripts/setup/assets/vendor_fastlio.sh    # once
```

## 2 — robot_localization

Anchors the local odometry to the earth and publishes `map → odom`.

| in | what it takes |
|---|---|
| `/odom` | FAST-LIO2 — velocities and yaw, **not** position |
| `/odometry/gps` | the GNSS, through `navsat_transform` |
| `/ugv/imu/data` | the MRA02 — **yaw only** |

`navsat_transform` has `broadcast_utm_transform: false`. It publishes a *topic*,
not a transform: the EKF owns `map → odom`, and a second publisher on one edge
looks like a vehicle vibrating in place rather than like a configuration error.

## 3 — STVL voxel layer

10 cm voxels from `/livox/lidar`, raytraced to 20 m.

Two heights decide what is an obstacle:

| | |
|---|---|
| `min_obstacle_height: 0.2` | below this is the ground. Marking the ground stops the vehicle where it stands. |
| `max_obstacle_height: 1.8` | above this is a branch it drives under. Without a ceiling, an overhanging tree closes an open road. |

## 4 — VLM + SAM 3.1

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

## 5 — Terrain map

The LiDAR's deskewed scan becomes an elevation map (24 m around the vehicle,
10 cm cells), with slope, step height and roughness per cell. The risk image is
projected onto it through TF — the camera's pose in the URDF, at the frame's
own timestamp — and the two combine into one cost per cell, published as
`/ugv/terrain/costmap` (0–99 graded, 100 lethal, −1 unknown).

This replaces the earlier flat-ground projection, which assumed level ground
and stopped at 12 m. Projected onto the measured elevation, the risk lands where
the ground actually is, slope or not.

## 6 — Costmap fusion

Two layers, **logical MAX**: `terrain_layer` (a StaticLayer on
`/ugv/terrain/costmap`) and the STVL voxels. A cell either one calls lethal *is*
lethal.

That is the right way round. The camera sees mud the LiDAR cannot; the LiDAR
sees a branch the camera misses. Taking the maximum means each gets its way, and
the failure mode is refusing to drive somewhere passable — not driving into
something.

`trinary_costmap: false` keeps the terrain layer's grades: tall grass at 60 and
a dirt trail at 10 stay different costs, so MPPI prefers the trail rather than
seeing both as free.

## 7 — Smac Hybrid-A*

A path that is **kinematically feasible**: `minimum_turning_radius: 1.2 m`.

A skid-steer *can* turn on the spot, but at speed it tears the tracks and the
ground. A finite radius makes the planner produce paths that can be driven
without stopping to pivot.

## 8 — MPPI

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
firmware, because those cannot share a header.
[`test_geometry_consistency.py`](../ugv/src/low_level/tests/test_geometry/test_geometry_consistency.py)
asserts that the copies still agree — every check in it was wrong at some point,
and none of them produced an error at runtime.

---

## The e-stop does not go through any of this

```bash
ros2 topic pub --once /ugv/estop std_msgs/Bool "{data: true}"
```

It goes straight to the STM32, which also brakes on its own if `/cmd_vel` stops
arriving for 300 ms. Nav2 crashing, the agent dying and the container being
rebuilt all look identical from the board's side, and all three stop the vehicle.
