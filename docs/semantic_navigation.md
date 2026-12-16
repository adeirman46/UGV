# VLM-guided navigation on the DGX Spark

> Running it, task by task: **[howto.md](howto.md)**. This page is the design.

The vehicle as it is now, and the semantic stack from
*VLM-Guided Autonomous Navigation for a Tracked UGV* built on it.

```
  Android GCS ──UDP 4210 "V|ch1..ch12"──┐            ┌─ UDP "G:D|T:40|S:-12|…" ──► Teensy 4.1 ──► tracks, turret
  QGroundControl ◄──UDP 14550 relay──┐  │            │
                                     │  ▼            │
                              ┌──────┴──────────────────────────────────────────────┐
  CUAV V6X (PX4) ══eth MAVLink══ ugv_fcu        ugv_gcs_bridge  (was the Pi's listener.py)
    IMU, GNSS (read only)     │  /ugv/imu/data                                     
                              │  /ugv/gnss/fix                                      │
  Livox MID-360 ══ethernet═════ /livox/lidar ─► FAST-LIO2 ─► odom→base_link         │
  IMX900 ══USB══════════════════ /ugv/cam/front/image_raw/compressed (JPEG)         │
                              │        │                                             │
                              │        ├─► vlm_node ──HTTP──► vLLM: Cosmos-Reason2   │   slow loop, on scene change
                              │        │      └─ /ugv/semantics/terrain (labels, risk)│
                              │        └─► risk_segmentation_node: SAM 3.1           │   fast loop, ≤10 Hz
                              │               └─ /ugv/semantics/risk (per pixel)     │
                              │  terrain_map_node: elevation_mapping_cupy (GPU)      │
                              │     + the risk in its semantic layer ─► costmap      │
                              │                         DGX Spark                    │
                              └──────────────────────────────────────────────────────┘
```

**What changed in the hardware.** IMU and GNSS come from the CUAV V6X (running
PX4) over MAVLink, and a Teensy drives the tracks. The Raspberry Pi is gone too; the DGX runs what it ran
([`ugv-raspi/`](#what-the-raspberry-pi-did-and-where-it-went)).

## Setting up a DGX

```bash
./scripts/setup/machine/dgx.sh --models   # docker, GPU runtime, images, model weights
./scripts/ugv.sh build                    # the ROS 2 workspace
```

Every step resumes. On the vehicle's 4G link (measured: ~0.5 MB/s total, each
connection capped near 0.2 MB/s) the downloads are the better part of a day.
On a wired network, minutes.

| Download | Size | What for |
|---|---|---|
| `nvcr.io/nvidia/vllm:26.11-py3` | 11.6 GB | Base of `ugv:dgx` **and** the `vlm` service (shared layers) |
| `facebook/sam3.1` | 3.5 GB | The risk segmentation |
| `nvidia/Cosmos-Reason2-8B` | 17.5 GB | The VLM (`-2B`: 4.9 GB, faster, less careful) |

Both models are **gated**. Accept the licences in a browser first, logged in to
Hugging Face: [sam3.1](https://huggingface.co/facebook/sam3.1) (manual
approval), [Cosmos-Reason2-8B](https://huggingface.co/nvidia/Cosmos-Reason2-8B)
(instant). Then run `hf auth login`, or put a read token in
`~/.cache/huggingface/token`.

`hf download` was not reliable on that link. It lost a 3.5 GB checkpoint to
one dropped connection. [`ugv/tools/models/hf_fetch.py`](../ugv/tools/models/hf_fetch.py)
fetches byte ranges in parallel, resumes, and verifies SHA-256 into the normal
cache.

## Bringing it up, one stage at a time

| | Script | Pass when |
|---|---|---|
| 1 | `run/module/fcu.sh --probe` | `hb yes`, IMU ~100 Hz, `acc_z ≈ +9.8`, yaw 90 facing north |
| 2 | `run/module/fcu.sh` | `ros2 topic hz /ugv/imu/data` ≈ 100 Hz |
| 3 | `run/module/lidar.sh`, then `run/system/fastlio2.sh` | as before |
| 4 | `run/module/vlm.sh` | a terrain table for the camera frame, `RESULT: every answer parsed`, ~4 s an answer |
| 5 | `run/module/sam3.sh` | the window: "labels from VLM", and SAM's masks on the camera at 2–3 Hz |
| 6 | `run/system/semantic_terrain.sh` | `/ugv/terrain/costmap` in rviz, lethal around obstacles. Starts FAST-LIO2 itself (via `fastlio2.sh`) |
| 7 | `run/operate/gcs_bridge.sh` | Driving from the Android GCS works exactly as it did with the Pi (`semantic_terrain.sh` starts it too) |

Since 2026-12-16 the V6X is on the vehicle's Ethernet switch (TP-Link TL-SG1016DE),
PX4 at 10.41.10.2, MAVLink on UDP 14540; the DGX needs 10.41.10.1/24 once
(`run/module/fcu.sh --setup-net`). `ugv_fcu` is its one partner and relays MAVLink
both ways on UDP 14550, which QGroundControl connects to by itself. On USB (the
bench) QGC and `ugv_fcu` cannot both open the port: close QGC, start the node,
reopen QGC.

## The sensor cluster on the rear hoop

The plan mounts the LiDAR and the camera on the rear roll bar. They hang under
the hoop's top frame, on the centreline, from the top down:

```
        ══════════════════  top of the rear hoop, 2.25 m
            [IMX900]        camera, 3 cm above the LiDAR, looking forward
            (MID-360)       LiDAR, UPSIDE DOWN: 2.00 m above the ground
              [CCTV]        CCTV camera, 15 cm below the LiDAR (for the operator)
        ║                ║
        ║   deck 1.12 m  ║──────────────────────────────►  forward
   ▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀▀
   rear           0.85 m behind the vehicle's centre
```

**Upside down, so the field of view looks at the ground.** The MID-360 sees
-7..+52 degrees upright. Flipped, that becomes -52..+7: from 2 m up it sees the
ground from 2.54 m range (1.6 m out) to ~16 m, and almost no sky. That's what
an elevation map wants.

**One place for the numbers.** All of it is in
[`ugv.urdf.xacro`](../ugv/src/high_level/description/ugv_description/urdf/ugv.urdf.xacro).
Only the 3 cm and 15 cm were given. Five numbers are ESTIMATED from the
render and must be measured: `lidar_x`, `lidar_z`, `rear_hoop_top`,
`camera_pitch_deg` and `cctv_pitch_deg`. Everything else follows from them:

| What | Comes from |
|---|---|
| FAST-LIO2's TF bridge, odom -> camera_init and body -> base_link, **with the 180-degree roll** | `start_lio_bridge` in `scripts/lib/common.sh`, through `ugv/tools/urdf/mount.py lio-bridge` |
| FAST-LIO2's `body` (the MID-360's IMU, 4.4 cm from its optical centre) | `livox_imu` in the URDF, the datasheet offset |
| The terrain map's self-filter box | every collision box in the URDF (hull, the hoop) + 10 cm, read at node start |
| What counts as canopy | the vehicle's height (2.25 m) + 15 cm: a branch lower than that hits the hoop |
| The deck hiding the ground from the camera | base_link's collision box, ground to deck |
| FAST-LIO2's `blind` (2.45 m) and Nav2's obstacle ceiling (2.4 m) | static in their YAML; `test_geometry_consistency.py` checks them against the URDF |

```bash
./scripts/ugv.sh python3 /workspace/ugv/tools/urdf/mount.py report
```

```
livox_frame                  x -0.850  y +0.000  z +1.850  (1.999 m above ground)  rpy +180.0 -0.0 +0.0 deg
livox_imu                    x -0.839  y -0.023  z +1.894  (2.043 m above ground)  rpy +180.0 -0.0 +0.0 deg
front_camera_optical_frame   x -0.850  y +0.000  z +1.880  (2.029 m above ground)  rpy +0.0 +20.0 +0.0 deg
cctv_camera_link             x -0.850  y +0.000  z +1.700  (1.849 m above ground)  rpy +0.0 +20.0 +0.0 deg
vehicle extent (base_link)   x -1.225..+1.225  y -0.793..+0.793  z -0.149..+2.100  (top 2.249 m above ground)
hull / deck                  deck 1.119 m above ground
LiDAR field (vehicle frame)  -52..+7 deg; ground from 2.54 m range; farthest vehicle part 2.39 m -> blind 2.44 m
camera sees the ground from  2.55 m ahead of the vehicle's front (the deck hides anything nearer)
```

**What the deck costs.** From up on the hoop, the LiDAR sees the whole deck,
out to its far corners 2.39 m away. Those points move WITH the sensor, so in
every scan they argue for "not moving". FAST-LIO2 drops points only by range,
so its `blind` is 2.45 m. That costs no ground, because the steepest ray meets
the ground at 2.54 m. The deck also hides the ground just ahead of the
vehicle, from both sensors: about 2.6 m. The map keeps what it saw of that
ground from further away, so this matters only when starting from standstill.

**Once it is mounted, measure it:**

```bash
./scripts/run/module/lidar.sh --mount-check     # vehicle on LEVEL, open ground
./scripts/run/module/camera.sh --calibrate      # a printed checkerboard (--board 9x6 --square 0.025)
```

The mount check fits the ground plane in a few seconds of scans. It prints
the sensor's real height and tilt, and the `lidar_z` /
`lidar_trim_roll_deg` / `lidar_trim_pitch_deg` lines to paste into the URDF.
It can't see yaw or `lidar_x`: measure those with a tape. The calibration
writes `ugv_camera/config/calibration/front.yaml` as a fisheye
(`equidistant`) model, since the IMX900's lens is wide. The capture node
publishes it as `camera_info`, and the terrain map projects through it.
Until then the four calibration files are placeholders. The node refuses
them, and the risk image falls back to a 78-degree pinhole.

### How the LiDAR and the camera become one map

[`ugv_terrain`](../ugv/src/high_level/mapping/ugv_terrain) is the plan's
Stage D, on **elevation_mapping_cupy** (ETH): vendored at a pin
([`mapping/vendor/elevation_mapping.repos`](../ugv/src/high_level/mapping/vendor/elevation_mapping.repos)),
CuPy in the image, and used as a library — its `ElevationMap` and its
`SemanticMap`, driven by our node. Not its node, for a reason below.

What is elevation_mapping_cupy's, used as it is:

1. **The height of every cell**: its per-cell Kalman update with outlier gating,
   edge sharpening, ray-traced visibility cleanup (a ghost — someone who walked
   past — is erased when the LiDAR sees through it) and variance growth.
2. **The map that scrolls with the vehicle**, in whole cells, semantic layers
   included.
3. **The semantic (MEM) layer**: the risk image is fused by its exponential
   image fusion, the plan's "multi-modal layers for semantics".

What is ours, and why:

4. **The self-filter.** A box from the URDF (hull, tracks, the rear hoop and the
   sensors on it) is cut from every scan. Its own filter is a sphere around the
   sensor, and a sphere that clears a 2.4 m vehicle from its rear hoop also
   clears the ground beside it.
5. **Canopy.** A point more than 2.40 m (the vehicle's 2.25 m + margin) above
   the ground of its cell — this scan's lowest return there, or the map's
   height — is a branch it passes under, and is dropped; so is anything above a
   ceiling that rises with distance (terrain ahead may climb). Its own height
   filter measures that distance from the map origin, not from the sensor, and
   stops working once the vehicle has driven away from where it started.
6. **Overhangs.** One height per cell cannot hold a branch and the ground under
   it. A return between a climbable step (0.20 m) and the vehicle's height IS
   the cell, and also marks an `overhang` layer (one of its semantic layers, so
   it scrolls) that makes the cell lethal: its visibility cleanup would
   otherwise erase a hoop-height branch whose ground it can see. The mark fades
   at ×0.98 a scan once the cell is seen clear (3.4 s half-life).
7. **The camera projection.** Every cell is projected into SAM 3.1's risk image
   through the calibrated lens (fisheye or pinhole), at its measured height;
   a z-buffer keeps the far side of a log from taking the log's risk, and a ray
   test against the hull keeps the ground behind the deck from taking the
   deck's. The result goes into its fusion. Its own image->cell kernel indexes
   the map with rows as x while its point kernels use rows as y — semantics
   would land mirrored across the diagonal — ignores distortion except radtan,
   and cannot know the deck is there.
8. **Final cost** = max(geometric, semantic): slope, step height and roughness
   against the vehicle's limits (25 degrees, 0.20 m, 0.08 m), and the camera's
   risk on top, never below. No LiDAR return means unknown, unless the camera
   calls the cell a hazard (≥ 0.7, e.g. water).
9. **Output.** `/ugv/terrain/costmap`: 0–99 graded, 100 lethal, −1 unknown, the
   only layer in Nav2's costmaps. About 6 ms per 20 000-point scan on the GB10.

**Why not its ROS 2 node.** None of its ROS 2 branches fuses images as
published: `release/jazzy` and `ros2` removed the semantic map (the node refuses
image subscribers, and the map calls a `semantic_map` that no longer exists);
`dev/jj/g1/ros2_humble`, the one that keeps it — and the pin — passes the wrong
arguments to `input_image` and indexes the image kernel transposed. Driving the
library from one node also keeps the map and its cost in one process: on this
machine large messages between processes are the first thing DDS drops.

**Tested** on synthetic data and the simulator:
- the map on the GPU (12): an obstacle lands where it is, not where its mirror
  is; the camera's risk on the side it saw it; canopy, a hoop-height branch, a
  person who walks away; the upside-down MID-360 on the hoop (ray-cast through
  the URDF) maps the world, not itself; the deck hides the ground ahead;
- the cost rules and the lens against OpenCV (13), the URDF geometry (9), the
  mount check and the lens calibration (7);
- end to end, the real node through TF (`terrain.sh --check`): a 0.4 m rock
  comes out lethal; the camera's 0.9 and 0.1 land on the correct sides (89
  and 10); the ground behind the deck stays unknown; the vehicle is not mapped
  as an obstacle; 6 ms a scan;
- on the simulator (`forest.sh`, `fastlio2.sh --sim`, `terrain.sh --sim`):
  FAST-LIO2 on the simulated upside-down MID-360, the map at 5.6–6.4 ms per
  scan, no TF drops. The simulated vehicle does not yet drive on the DGX's
  Gazebo (Harmonic), so that run is from a standing start.

It has not yet run with the real mount. After measuring it, run the
end-to-end check again (it reads the URDF):

```bash
./scripts/run/system/terrain.sh --check
```

## Measured on the vehicle

`fcu.sh --probe`, 2026-11-26, CUAV V6X on USB, vehicle at rest outdoors:

```
autopilot  PX4 (GROUND_ROVER), mode LOITER, disarmed
hb yes | imu 99.9 Hz | att 99.9 Hz | gps 5.0 Hz | rpy_enu -0.8 0.9 92.3 | acc_flu -0.18 -0.13 9.80 | 3D 16sat -6.9350276,107.6503744 ±5.0m
```

| | |
|---|---|
| IMU + attitude | **100 Hz** once the node's SET_MESSAGE_INTERVAL lands (PX4's USB default was 74 Hz) |
| GNSS | 5 Hz (the receiver's rate), 3D, 15–17 satellites, ±5.0 m from the receiver's own `h_acc` |
| Frames | pitch +0.9° (nose down, REP 103) predicts acc_x = −0.15 m/s²; measured −0.15. roll −0.8° predicts acc_y ≈ −0.14; measured −0.13. acc_z +9.8 at rest |

### SAM 3.1 on the GB10: a cuDNN bug, and the real speed

**cuDNN 9.28 computes one convolution wrongly in bf16 on the GB10 (sm_121):**
SAM 3's patch embedding, 3 -> 1024 channels, 14x14 kernel, stride 14. The
relative error is 1.50 against the CPU, so its output is noise. Every layer
after it works on that noise, and SAM "finds" a regular grid of blobs instead
of the truck in front of it. That happens with SAM 3 and SAM 3.1 alike, and
through SAM 3's own README code. The same conv is right in fp32 (5e-4), and
right in bf16 with cuDNN off. `Sam3Segmenter` runs that one conv in fp32,
which costs nothing measurable. Found by running the trunk on the CPU and GPU
from one input and comparing block by block (`outputs/sam3/diag_*.py`).

| SAM 3.1, 640 px frame, GB10 | Backbone | Per label | 3 labels | 8 labels |
|---|---|---|---|---|
| default | 175–185 ms | ~37 ms | 3.4 Hz | 2.0 Hz |
| `batch_prompts` (one pass for all labels) | same | ~35 ms | 3.5 Hz | 2.1 Hz |
| `compile: true` (+40 s at startup) | 155 ms | ~35 ms | 3.6 Hz | 2.3 Hz |

The fusion encoder runs over all 5,184 image tokens once per label, so labels
cost real compute and batching them buys little. 1008x1008 is the only input
size the model supports.

So SAM 3.1 belongs in the **slow** loop, as the plan draws it: semantics refresh
at 2–4 Hz into the terrain map, which holds them (30 s), while the LiDAR map
updates at 10 Hz and MPPI runs at 20–30 Hz. At 1–2 m/s that is a semantic
update every 0.5 m. Semantics at camera rate is a distilled segmenter: SAM 3.1
auto-labels recorded drives, and a small real-time model learns those classes,
with SAM 3.1 kept for what it has not seen. That is phase 5 of the plan.

## Topics

| Topic | Type | From | Notes |
|---|---|---|---|
| `/ugv/imu/data` | `sensor_msgs/Imu` | ugv_fcu | FLU, orientation in ENU |
| `/ugv/gnss/fix` | `sensor_msgs/NavSatFix` | ugv_fcu | Raw receiver, ellipsoid height, `h_acc` as covariance |
| `/ugv/fcu/fix_fused` | `NavSatFix` | ugv_fcu | PX4's own EKF, for comparison only. Never fuse it: same IMU twice |
| `/ugv/semantics/terrain` | `ugv_msgs/TerrainAssessment` | vlm_node | Latched; `stale: true` after 20 s without an answer |
| `/ugv/semantics/risk` | `Image 32FC1` | risk_segmentation_node | 0..1; 0.5 where nothing was labelled |
| `/ugv/semantics/risk/camera_info` | `CameraInfo` | 〃 | Intrinsics **at the risk image's size** |
| `/ugv/semantics/overlay` | `Image rgb8` | 〃 | For looking at |
| `/ugv/semantics/overlay/compressed` | `CompressedImage` JPEG | 〃 | The same, for the tablet's `risk` view; encoded only while subscribed |
| `/cloud_registered_body` | `PointCloud2` | FAST-LIO2 | The terrain map's input: deskewed, in `body` (tied to `base_link` by `fastlio2.sh`) |
| `/ugv/terrain/costmap` | `nav_msgs/OccupancyGrid` | terrain_map_node | 0..99 graded, 100 lethal, −1 unknown; robot-centric in `odom` |
| `/ugv/terrain/grid_map` | `grid_map_msgs/GridMap` | 〃 | Every layer, for rviz |
| `/ugv/estop` | `std_msgs/Bool` | operator | Latched; true stops until an explicit false |

## Decisions, and why

**One image, built FROM NVIDIA's vLLM container.** It has PyTorch for
Blackwell on arm64, CUDA 13 and TensorRT, tested by NVIDIA on the Spark. The
`vlm` service runs that same image unmodified. The 11.6 GB of layers therefore
download once, and vLLM keeps its own Python. On this link, a separate CUDA
base plus pip torch would have pulled torch twice, over a single 50 KB/s
connection.

**numpy is pinned below 2 in `ugv:dgx`.** Jazzy's apt message packages are
compiled against numpy 1.26, and under numpy 2 even
`ros2 topic echo /ugv/imu/data` fails to import. Torch and OpenCV built
against numpy 2 still run on 1.26. The image build instantiates a
`sensor_msgs/Imu` to prove it.

**The VLM is asked on scene change, with the JSON schema enforced by vLLM.**
The schema forces the answer from the first token, so a reasoning model goes
straight to the table without a `<think>` preamble. That is what keeps an 8B
model at seconds rather than tens of seconds per answer. A table that fails to
parse is dropped and the last good one stays.

**The VLM runs in FP8** (`--quantization=fp8_per_tensor`, as the plan has it).
Its time is almost all decoding, which is bound by memory bandwidth (273 GB/s):
FP8 weights are 9.8 GB instead of 16.5, and an answer takes ~4 s instead of
9–14 s. The prompt caps "scene" at 8 words and "notes" at 12, which took another
third off. A `maxLength` in the JSON schema instead broke the answers.

**The nodes read the camera's JPEG**, `/ugv/cam/front/image_raw/compressed`. The
IMX900 streams 2064x1552, 9.6 MB a frame raw; DDS moved that at under 1 Hz,
and SAM's overlay came out at 0.8 Hz. The JPEG is ~30x smaller and both nodes
shrink the frame to 640 px anyway: 2.2–2.8 Hz, SAM's own rate.

**SAM 3.1 runs the backbone once per frame.** Each label only adds its text
encoder and grounding head, and text features are cached per label. SAM 3.1's
improvement is in the video tracker; its `detector.*` weights load into the
image model. That is verified at load time, with a fallback to the SAM 3
checkpoint.

**The terrain map is elevation_mapping_cupy, from a pin.** Its ROS 2 branches
move quickly and none of them fuses images as published (above), so the pin is
the commit whose library does, and its node is not used. CuPy 13.6 is the first
with CUDA 13 wheels and the last that takes numpy < 2, which ROS Jazzy's Python
bindings need; the base image's SciPy 1.18 needs numpy ≥ 2 and does not even
import here, so 1.16 is installed with it
([`install_elevation_mapping.sh`](../docker/deps/install_elevation_mapping.sh)).

**What the Pi did now fails safe.** `listener.py` sent to the Teensy only when
a GCS packet arrived, and repeated the last throttle to the V6X forever when
the tablet went quiet. The bridge sends at a fixed 20 Hz. After 0.5 s of
silence it sends gear N, throttle 0, fire off, and the turret holds. An e-stop
on `/ugv/estop` never clears itself. The channel arithmetic is unchanged: the
tests run a verbatim copy of `listener.py` against the port over every
gear/stick edge and 20 000 random packets.

## What the Raspberry Pi did, and where it went

| Pi | DGX | Notes |
|---|---|---|
| `listener.py` | `ugv_gcs_bridge` | Same ports and packets. The MANUAL_CONTROL it sent to the V6X is gone: the V6X is read only (GPS + IMU), the Teensy drives |
| `gateway_switcher.py` | [`ugv/tools/network/gateway_switcher.py`](../ugv/tools/network/gateway_switcher.py) | Same UDP 5005 JSON. Interfaces are arguments (the Pi's `eth0` does not exist here). Runs as a systemd service: `scripts/setup/machine/gateway_switcher.sh` |
| `gstreamer_stream.py` | [`ugv/tools/gui/rtsp_view.py`](../ugv/tools/gui/rtsp_view.py) | Same pipeline. The URL and password come from `--url`/`UGV_RTSP_URL`, not the source file. Reconnects on drop |

## Not done yet: measure these on the vehicle

* **Where the V6X and its GPS puck are mounted.** `imu_link` and `gnss_link` in
  the URDF still hold the old positions. The IMU frame needs only a
  translation, because PX4 already rotates into the vehicle frame via
  `SENS_BOARD_ROT`. The GNSS frame must be the puck's position, or every turn
  in place injects position error.
* **The sensor cluster's mount**: the five estimated numbers in the URDF, then
  `lidar.sh --mount-check` and `camera.sh --calibrate`. See [the sensor
  cluster on the rear hoop](#the-sensor-cluster-on-the-rear-hoop).
* **`/cmd_vel` → Teensy scales.** `full_speed_m_s` and `full_yaw_rate_rad_s` in
  `gcs_bridge.yaml` are 0, so autonomy cannot drive. Drive at throttle 50, time
  it, and set them.
* **The MPPI critics from the plan** (pitch/roll limit, speed vs risk,
  preferred surface) and the V6X OFFBOARD velocity path (phase 0 of the plan).
