# VLM-guided navigation on the DGX Spark

> Running it, task by task: **[howto.md](howto.md)**. This page is the design.

The vehicle as it is now, and the semantic stack from
*VLM-Guided Autonomous Navigation for a Tracked UGV* built on it.

```
  Android GCS ──UDP 4210 "V|ch1..ch12"──┐            ┌─ UDP "G:D|T:40|S:-12|…" ──► Teensy 4.1 ──► tracks, turret
  QGroundControl ◄──UDP 14550 relay──┐  │            │
                                     │  ▼            │
                              ┌──────┴──────────────────────────────────────────────┐
  CUAV V6X (PX4) ══USB MAVLink══ ugv_fcu        ugv_gcs_bridge  (was the Pi's listener.py)
    IMU, GNSS                 │  /ugv/imu/data  /ugv/fcu/manual_control → MANUAL_CONTROL
                              │  /ugv/gnss/fix                                      │
  Livox MID-360 ══ethernet═════ /livox/lidar ─► FAST-LIO2 ─► odom→base_link         │
  IMX900 ══USB══════════════════ /ugv/cam/front/image_raw/compressed (JPEG)         │
                              │        │                                             │
                              │        ├─► vlm_node ──HTTP──► vLLM: Cosmos-Reason2   │   slow loop, on scene change
                              │        │      └─ /ugv/semantics/terrain (labels, risk)│
                              │        └─► risk_segmentation_node: SAM 3.1           │   fast loop, ≤10 Hz
                              │               └─ /ugv/semantics/risk (per pixel)     │
                              │  terrain_map_node: elevation + slope/step/roughness  │
                              │     + projected risk  ─► /ugv/terrain/costmap        │
                              │                         DGX Spark                    │
                              └──────────────────────────────────────────────────────┘
```

**What changed in the hardware.** The STM32 sensor hub is retired: IMU and GNSS
now come from the CUAV V6X (running PX4) over MAVLink, and a Teensy drives the
tracks. The Raspberry Pi is gone too; the DGX runs what it ran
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

QGroundControl and `ugv_fcu` cannot both open the V6X's USB port. Close QGC,
start the node, and reopen QGC: the node relays MAVLink both ways on UDP 14550,
and QGC connects to that by itself.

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
| `/ugv/imu/data` | `sensor_msgs/Imu` | ugv_fcu | FLU, orientation in ENU. Same topic the STM32 used |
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
| `/ugv/fcu/manual_control` | `sensor_msgs/Joy` | gcs_bridge | axes x,y,z,r in −1..1 → MAVLink `MANUAL_CONTROL` |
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

**The terrain map is PyTorch, not elevation_mapping_cupy.** That project's
Jazzy branch documents CUDA 12 CuPy on x86, with nothing on aarch64 or
Blackwell, and takes semantics only as point-cloud channels. This map
implements the plan's rules directly, in about 400 lines:

* **Cost.** Final cost = max(geometric, semantic). Semantics can only *add*:
  a "trail" label cannot make a log cheaper.
* **No-return cells.** A cell with no LiDAR return is **unknown**, not free.
  It takes the camera's cost only when the camera calls it a hazard (≥ 0.7,
  e.g. water).
* **Canopy.** Points more than 1.7 m above the lowest return in their cell are
  branches and are dropped. Points more than 3 m above the vehicle are always
  dropped.
* **Self-filter.** A box around the hull and both roll-bar hoops is cut from
  every scan.
* **Speed.** About 5 ms per scan on the CPU.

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
| `listener.py` | `ugv_gcs_bridge` + `ugv_fcu` | Same ports and packets. `MANUAL_CONTROL` goes straight down the USB link; MAVProxy is no longer needed |
| `gateway_switcher.py` | [`ugv/tools/network/gateway_switcher.py`](../ugv/tools/network/gateway_switcher.py) | Same UDP 5005 JSON. Interfaces are arguments (the Pi's `eth0` does not exist here). Runs as a systemd service: `scripts/setup/machine/gateway_switcher.sh` |
| `gstreamer_stream.py` | [`ugv/tools/gui/rtsp_view.py`](../ugv/tools/gui/rtsp_view.py) | Same pipeline. The URL and password come from `--url`/`UGV_RTSP_URL`, not the source file. Reconnects on drop |

## Not done yet: measure these on the vehicle

* **Where the V6X and its GPS puck are mounted.** `imu_link` and `gnss_link` in
  the URDF still hold the STM32-era positions. The IMU frame needs only a
  translation, because PX4 already rotates into the vehicle frame via
  `SENS_BOARD_ROT`. The GNSS frame must be the puck's position, or every turn
  in place injects position error.
* **The camera.** The intrinsics in `ugv_camera/config/calibration` are
  placeholders, so every semantic cell is projected metres off at range until
  they are calibrated. Separately, the driver stamps `cam_front_link`, which
  the URDF does not have. The semantics config overrides the frame to
  `front_camera_optical_frame` (x-forward despite the name, handled by
  `camera_frame_convention: body`).
* **`/cmd_vel` → Teensy scales.** `full_speed_m_s` and `full_yaw_rate_rad_s` in
  `gcs_bridge.yaml` are 0, so autonomy cannot drive. Drive at throttle 50, time
  it, and set them.
* **Nav2 reading the terrain costmap.** Add a StaticLayer to the local costmap
  in `ugv_navigation/config/nav2.yaml`:

  ```yaml
  terrain_layer:
    plugin: nav2_costmap_2d::StaticLayer
    map_topic: /ugv/terrain/costmap
    map_subscribe_transient_local: false
    subscribe_to_updates: false
    trinary_costmap: false        # keep the grades, not just free/lethal
  ```

* **The MPPI critics from the plan** (pitch/roll limit, speed vs risk,
  preferred surface) and the V6X OFFBOARD velocity path (phase 0 of the plan).
