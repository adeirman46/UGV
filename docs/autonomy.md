# The autonomy stack

Eight nodes. Each one runs on its own, and that is not a convenience — a fault
in an eight-node launch has eight suspects.

```
  Livox MID-360 + its IMU              1x USB webcam, 640x360
            │                                    │
            ▼                                    ▼
   ┌─────────────────┐                 ┌──────────────────────┐
   │ 1  FAST-LIO2    │                 │ 4  SegFormer-B0      │
   │    100 Hz       │                 │    TensorRT INT8/FP16│
   └────────┬────────┘                 └──────────┬───────────┘
            │ odom → base_link                    │ mask, >110 FPS
            ▼                                     ▼
   ┌─────────────────────────┐         ┌──────────────────────┐
   │ 2  robot_localization   │         │ 5  ground projection │
   │    + GNSS + MRA02 yaw   │         │    → /camera_costmap │
   └────────┬────────────────┘         └──────────┬───────────┘
            │ map → odom                          │
            ▼                                     │
   ┌─────────────────────────┐                    │
   │ 3  STVL voxel layer     │                    │
   └────────┬────────────────┘                    │
            └──────────────┬─────────────────────-┘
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
                    /cmd_vel → the STM32
```

---

## Bring it up in this order

Each stage checks its own inputs and says which one is missing.

```bash
./scripts/run/module/uros.sh              # the board: IMU, GNSS, the command path
./scripts/run/module/lidar.sh --headless  # /livox/lidar and /livox/imu
./scripts/run/system/localization.sh      # 1, 2   ← does the TF tree resolve?
./scripts/run/module/camera_segmentation.sh --engine seg.engine   # 4, 5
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

## 4 — SegFormer-B0

Each frame → a mask: **traversable or not**. Two categories, not 150 — the
costmap only needs "can I drive here", and collapsing the classes here means
nothing downstream has to know what ADE20K is.

**Anything unrecognised is an obstacle.** A thing the model has never seen should
stop the vehicle, not be driven over.

```bash
# TensorRT, on the vehicle
trtexec --onnx=segformer_b0.onnx --saveEngine=segformer_b0.engine --fp16
./scripts/run/module/camera_segmentation.sh --engine segformer_b0.engine
```

Without a model it publishes an **all-obstacle** mask and says so on
`/diagnostics`. That is deliberate: a node that fails to start takes the camera
layer with it and the vehicle plans as if the camera does not exist; one that
says *"I cannot see, treat everything as blocked"* fails safe.

## 5 — Ground projection

The mask, projected onto flat ground and published as a point cloud.

**No extrinsic calibration to the LiDAR.** The camera's height and pitch above a
level surface turn a pixel row into a distance:

```
range = h / tan(pitch_down + row_angle)
```

Exact for level ground, wrong on a slope — which is why it stops at 12 m. Beyond
that a single pixel row covers metres and the answer means nothing, well before
the flat-ground assumption is the limiting error. **The LiDAR sees the slope.**
This layer is for what the LiDAR cannot see: a painted line, wet mud, a drop with
no vertical face.

> `camera_height_m` and `camera_pitch_deg` **must** match the URDF's
> `front_camera_joint`. They have disagreed twice;
> `test_geometry_consistency.py` now asserts it.

## 6 — Costmap fusion

Both layers, `combination_method: 1` — **logical MAX**. A cell either sensor
calls lethal *is* lethal.

That is the right way round. The camera sees a hole the LiDAR cannot; the LiDAR
sees a branch the camera misses. Taking the maximum means each gets its way, and
the failure mode is refusing to drive somewhere passable — not driving into
something.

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

They appear in the URDF, in Nav2's config, in the segmentation config and in the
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
