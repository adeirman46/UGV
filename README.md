<div align="center">

# UGV

**A tracked unmanned ground vehicle that reads the terrain before it drives on it.**

A DGX Spark that owns the autonomy — LiDAR odometry, a VLM, SAM 3.1 and a GPU
terrain map — a CUAV V6X flight controller for the IMU and GNSS, and a Teensy
that drives the tracks.

[Quick start](#quick-start) · [**How do I…?**](docs/howto.md) · [Semantic navigation](docs/semantic_navigation.md) · [Architecture](docs/architecture.md) · [Hardware](docs/hardware.md)

</div>

---

## What this is

```
  Android GCS ──UDP 4210──┐                         ┌──UDP──► Teensy 4.1 ──► tracks, turret
  QGroundControl ◄─UDP 14550 relay─┐                │
                          ┌────────┴───────────────────────────────────────────┐
  CUAV V6X (PX4) ══USB═══ │  ugv_fcu          IMU 100 Hz · GNSS · MANUAL_CONTROL │
    IMU · GNSS            │  ugv_gcs_bridge   the operator's sticks -> Teensy    │
  Livox MID-360 ═eth═════ │  FAST-LIO2        odom -> base_link                  │
  IMX900 camera ═usb═════ │  vlm_node ──► vLLM: Cosmos-Reason2   (slow, on change)│
                          │  risk_segmentation_node: SAM 3.1     (fast, ≤10 Hz)   │
  Starlink / 4G ═eth═════ │  ugv_terrain: elevation + risk -> /ugv/terrain/costmap│
                          │                 DGX Spark · Ubuntu 24.04 · ROS 2 Jazzy│
                          └────────────────────────────────────────────────────────┘
```

**Two features drive every decision here:** real-time waypoint navigation with
obstacle avoidance, and return-to-home. The semantic stack — a VLM that names the
terrain, SAM 3.1 that finds it in the image, and a map that turns both into cost
— is what lets the first one work in forest and hill country, where the LiDAR
alone reads still water as flat ground. [docs/semantic_navigation.md](docs/semantic_navigation.md)

<details>
<summary><b>Before November 2026: the STM32 design</b></summary>

The STM32 sensor hub and the Raspberry Pi are retired. Their code is still here
— [`ugv/src/low_level`](ugv/src/low_level/) and the sections marked *previous
low level* below — because the lessons in it still apply.

```
                          ┌──────────────────────────────────────────┐
   Yahboom MRA02 ──USART3─┤                                          │
   10-axis IMU, 25 Hz     │        LOW LEVEL — STM32G474RE           │
                          │        PlatformIO · ugv/src/low_level    │
   DFRobot GNSS-RTK ─USART1        6-state EKF, 25 Hz                │
   rover, 1 Hz            │        e-stop · command timeout          │
                          └───────────────────┬──────────────────────┘
                                              │  USART2 → ST-LINK USB
                                              │  micro-ROS (XRCE-DDS)
                                              │  ONE cable: power, flash, data
                          ┌───────────────────┴──────────────────────┐
   Livox MID-360 ─ethernet┤                                          │
   4× Arducam IMX900 ─usb │        HIGH LEVEL — ROS 2                │
                          │        ugv/src/high_level                │
   Starlink / 4G ─ethernet┤        localization · perception         │
   RF 2.4 GHz ────────────┤        mapping · planning · control      │
                          └──────────────────────────────────────────┘

                    Jetson Xavier NX          or          DGX Spark
                    JetPack 5.1.x · Humble               Ubuntu 24.04 · Jazzy
                    lightweight profile                  heavy profile
```

</details>

## Quick start

On the DGX Spark, from nothing:

```bash
git clone https://github.com/adeirman46/UGV UGV && cd UGV

./scripts/setup/machine/dgx.sh --models   # once: docker, GPU, the image, SAM 3.1 + the VLM
./scripts/ugv.sh build                    # the ROS 2 workspace
./scripts/ugv.sh test                     # every test suite
./scripts/run/module/fcu.sh --probe       # is the CUAV V6X talking?
```

On a laptop: `./scripts/setup/machine/pc.sh` instead of `dgx.sh`. Every script
runs itself inside Docker; nothing else is installed on the machine. The model
licences must be accepted first: [docs/howto.md §1](docs/howto.md#1-set-up-a-dgx).

### What do you want to do?

**[docs/howto.md](docs/howto.md)** takes every task one at a time: the
command, what you should see, and what to do when you don't.

| I want to… | Run |
|---|---|
| check the V6X: GPS, IMU, attitude | `./scripts/run/module/fcu.sh --probe` |
| check the LiDAR, then the camera | `./scripts/run/module/lidar.sh --check` · `camera.sh --list` |
| see where the vehicle is, on a map | `./scripts/run/system/ekf_gps_imu.sh` |
| start the VLM and ask it about the camera | `./scripts/run/module/vlm.sh` |
| watch the VLM + SAM 3.1 on the camera, live | `./scripts/run/module/sam3.sh` |
| watch SAM 3.1 live on the camera | `./scripts/run/module/sam3.sh --live --labels person floor=0.1` |
| run the whole semantic terrain stack | `./scripts/run/system/semantic_terrain.sh` |
| drive from the Android GCS | `./scripts/run/operate/gcs_bridge.sh` |
| stop everything moving | `./scripts/ugv.sh ros2 topic pub --once /ugv/estop std_msgs/msg/Bool "{data: true}"` |
| rebuild after changing code | `./scripts/ugv.sh build [package...]` |
| get a shell in the container | `./scripts/ugv.sh` |

### Looking at it

Each of these starts what it needs and opens a window. Nothing to run first.

| | |
|---|---|
| [`fcu.sh`](scripts/run/module/fcu.sh) | the V6X: IMU, GNSS, attitude — `--probe` with no ROS at all |
| [`camera.sh`](scripts/run/module/camera.sh) | the cameras on ROS 2, and a window: raw, and SAM 3.1's risk overlay |
| [`lidar.sh`](scripts/run/module/lidar.sh) | the driver, and the MID-360 point cloud in rviz2 |
| [`fastlio2.sh`](scripts/run/system/fastlio2.sh) | LiDAR-inertial odometry and the map it builds |
| [`ekf_gps_imu.sh`](scripts/run/system/ekf_gps_imu.sh) | the V6X's GNSS and IMU fused, on a map, with the coordinates |
| [`vlm.sh`](scripts/run/module/vlm.sh) | the VLM server (Cosmos-Reason2-8B, FP8), started and asked about a camera frame |
| [`sam3.sh`](scripts/run/module/sam3.sh) | the plan's semantic loop live on the camera: the VLM names the terrain, SAM 3.1 segments it |
| [`semantic_terrain.sh`](scripts/run/system/semantic_terrain.sh) | all of it: the terrain costmap Nav2 will read |
| [`tablet_teleop.sh`](scripts/run/operate/tablet_teleop.sh) | the operator console, for a phone or tablet |
| [`rviz.sh`](scripts/run/inspect/rviz.sh) | the whole stack, in rviz2 |
| [`dashboard.sh`](scripts/run/inspect/dashboard.sh) | everything, in a terminal. No X11, so it works over ssh |

<div align="center">

| | |
|:--:|:--:|
| <img src="docs/img/imu_gui.png" width="380"> | <img src="docs/img/gps_gui.png" width="380"> |
| attitude, live (the STM32-era IMU window) | the fix on OSM, as `ekf_gps_imu.sh` draws it |
| <img src="docs/img/camera_gui.png" width="380"> | <img src="docs/img/sam3_live.png" width="380"> |
| `camera.sh` — raw | `sam3.sh` — the VLM's labels, segmented by SAM 3.1 |
| <img src="docs/img/lidar_rviz.png" width="380"> | <img src="docs/img/fastlio2_rviz.png" width="380"> |
| `lidar.sh` — MID-360, 20k points at 10 Hz | `fastlio2.sh` — odometry and the map |
| <img src="docs/img/ekf_gps_imu.png" width="380"> | <img src="docs/img/tablet_console.png" width="380"> |
| `ekf_gps_imu.sh` — GNSS + IMU fused | `tablet_teleop.sh` — the operator console |

</div>

### When one is not working

```bash
./scripts/run/module/fcu.sh --probe      # the V6X, no ROS: heartbeat, rates, fix, attitude
./scripts/run/module/camera.sh --list   # which /dev/video* can capture
./scripts/run/module/lidar.sh --check    # the MID-360's network, first
./scripts/run/module/vlm.sh --logs       # why the VLM server will not answer
```

And the symptom table at the end of [docs/howto.md](docs/howto.md#14-when-something-is-wrong):
`Device or resource busy` on the V6X, for instance, is QGroundControl holding
its port.

### Over Starlink, to a phone or tablet

Starlink gives you CGNAT: no inbound connections, no port forwarding, no public
address. Tailscale is what makes the vehicle and the operator adjacent anyway,
and it runs in a container — nothing is installed on the machine.

```bash
./scripts/setup/machine/starlink.sh      # ONCE per machine: sign in to the mesh
./scripts/run/operate/tablet_teleop.sh   # every time: cameras, model, bridge, console
```

Two scripts, two lifetimes, and the split is deliberate. `starlink.sh` is the
one that needs a browser and a person — it authenticates this machine against a
Tailscale account. `tablet_teleop.sh` needs neither: the identity lives on a
named volume, so a machine that has signed in before **brings the mesh up
itself** and then starts everything else. Merging them would put a login URL in
front of an operator who is trying to start a vehicle.

Then open the printed `http://100.x:8080` on the tablet — or install
[`dist/pindad_ugv_v1.apk`](dist/pindad_ugv_v1.apk), which is committed
and needs no toolchain to use. Rebuilding it, after editing the app, is in
[`ugv/tools/android/`](ugv/tools/android/).

> **zenoh-bridge-ros2dds is not installed and cannot be.** Every binary Eclipse
> publish needs glibc 2.38; ROS 2 Humble is pinned to Ubuntu 22.04, which has
> 2.35. It costs nothing here — a tablet has no DDS stack either way, so it
> speaks WebSocket to rosbridge. Zenoh only matters when a second ROS 2 *machine*
> joins the graph. [docs/network.md](docs/network.md)

### Driving it

```bash
./scripts/run/operate/gcs_bridge.sh             # the Android GCS -> Teensy + V6X
./scripts/run/operate/gcs_bridge.sh --verbose   # every channel packet, as it arrives
```

What the Raspberry Pi's `listener.py` did — same UDP ports, same packets, the
same channel arithmetic (tested line for line against the original) — on the
DGX. What changed is what silence means:

> **No operator, no motion.** The bridge sends to the Teensy at a fixed 20 Hz
> whether or not the GCS speaks; after 0.5 s of silence it sends gear N,
> throttle 0, fire off. The Pi repeated the last throttle to the V6X forever.
> The e-stop (`/ugv/estop`) does not clear itself.

`teleop.sh` and `vehicle.sh` drove the STM32 and are retired with it; autonomy
drives through the same bridge once two speeds are measured —
[docs/howto.md §10](docs/howto.md#10-let-autonomy-drive).

Every script, with what each one is for:
[`scripts/README.md`](scripts/README.md).

### Driving it from a phone or tablet

<div align="center">
<img src="docs/img/tablet_console.png" width="620">
</div>

Camera full-bleed, the map top-left, joystick right, e-stop left. It is a React
app — [`ugv/tools/tablet/`](ugv/tools/tablet/) — served by `tablet_teleop.sh` for a
browser, and bundled by Capacitor into an APK for a device that should not need
one. Same code either way, so a fix lands in all three at once.

```bash
./scripts/run/operate/tablet_teleop.sh   # cameras, model, bridge and console — all of it
```

There is **no build step** for the web app: React arrives through `htm` and
every library is vendored beside it. Edit `app.js`, pull to reload. The only
thing the tablet fetches from the internet is map tiles, and those come over its
own 4G rather than through the vehicle — routing them over Starlink would spend
the uplink the video needs on pictures of roads.

Three things make the APK usable in a field rather than on a desk:
`usesCleartextTraffic`, because rosbridge speaks `ws://` and no certificate
exists for a `100.x` address — the mesh is the encryption; `FLAG_KEEP_SCREEN_ON`,
because Android's display timeout does not care that a vehicle is moving; and
`sensorLandscape`, because rotating mid-manoeuvre moves the joystick out from
under the operator's thumb.

The joystick publishes **continuously at 10 Hz, zeros included**. That is the
contract, not a choice: silence does not mean "hold still", it means the
operator is gone. On the current vehicle the joystick's `/cmd_vel` reaches the
Teensy through `ugv_gcs_bridge` once `accept_cmd_vel` is on —
[docs/howto.md §10](docs/howto.md#10-let-autonomy-drive); until then the console
shows the vehicle but does not drive it.

### The autonomy stack

The plan's pipeline: camera → VLM → SAM 3.1 → semantic elevation map → MPPI.
Eight stages; bring them up one at a time on a new vehicle — a fault in an
eight-stage launch has eight suspects.

```bash
./scripts/run/module/vlm.sh                  # the VLM server (once; it stays up)
./scripts/run/module/sam3.sh                 # 4: does the VLM name the terrain, does SAM find it?
./scripts/run/system/localization.sh         # 1 FAST-LIO2 + 2 robot_localization
./scripts/run/system/semantic_terrain.sh     # 4 + 5: the terrain costmap (FAST-LIO2, V6X, camera, SAM 3.1, GCS bridge)
./scripts/run/system/navigation.sh           # 3 STVL + 6 costmap + 7 Smac + 8 MPPI
./scripts/run/system/autonomy.sh             # all of it
./scripts/run/system/autonomy.sh --check     # what is missing, then stop
./scripts/run/module/can.sh                  # chassis telemetry: battery, motors, faults
```

Nav2's costmaps take the MAX of two layers: the terrain map
(`/ugv/terrain/costmap` — elevation plus the camera's risk, graded 0–99) and the
LiDAR's voxels. Explained in [docs/semantic_navigation.md](docs/semantic_navigation.md)
and, stage by stage, [docs/autonomy.md](docs/autonomy.md).

### The vehicle's own geometry

```bash
./scripts/setup/assets/convert_cad.sh    # cad/ugv_pindad.step → a mesh in the URDF's frame
./scripts/run/module/model.sh --mesh     # look at it before anything depends on it
```

Measured, not estimated: 2.450 × 1.587 × 1.119 m, track gauge 1.333 m. Those
numbers live in four files that cannot share a header, and
`test_geometry_consistency.py` asserts the copies still agree.

The URDF is **not** a simulation artifact, and deleting it stops the vehicle
working. It carries the sensor extrinsics, and `robot_state_publisher` is the
only thing publishing them. The clearest case is the GNSS antenna, 0.80 m behind
centre: a tracked vehicle turning in place traces that as a 0.80 m circle while
`base_link` does not move at all, and the EKF subtracts it only because the URDF
said where the antenna is. Wrong by 10 cm, and every turn injects 10 cm of
position error in a direction that looks entirely plausible. [`cad/`](cad/)

### The neural networks

```bash
./scripts/setup/assets/fetch_semantic_models.sh   # SAM 3.1 + Cosmos-Reason2-8B, into the HF cache
```

Two models, both from the plan: Cosmos-Reason2-8B (the VLM, served by vLLM in
FP8) and SAM 3.1 (open-vocabulary segmentation, in PyTorch). Neither is in the
repository; both run offline once fetched.

### Before you go somewhere without signal

```bash
./scripts/setup/assets/vendor_livox.sh              # once: the LiDAR driver
./scripts/setup/assets/map_download.sh "Bandung"    # map tiles for offline use
./scripts/run/system/ekf_gps_imu.sh --offline
```

Nothing but **Docker** needs to be installed on the host. Not ROS, not
PlatformIO, not a cross-compiler. The machine that wrote this had ROS Humble
installed *and* a conda python earlier on `PATH`, and `colcon build` failed with
`ModuleNotFoundError: No module named 'em'` — conda's python shadowing the system
one. That is a normal developer's machine, and it is exactly the class of problem
the container deletes.

<details>
<summary><b>Three devices, one command — what actually happens</b></summary>

| Device | Detected by | Image | ROS 2 |
|---|---|---|---|
| Laptop / workstation | anything that is not the other two | `ugv:dev` — Ubuntu 22.04, x86_64, rviz2 + Nav2 | Humble |
| Jetson Xavier NX | `/etc/nv_tegra_release` | `ugv:jetson` — L4T r35.x, arm64, headless | Humble |
| DGX Spark | device-tree model, or arm64 + 24.04 + NVIDIA | `ugv:dgx` — CUDA 13, arm64 | Jazzy |

A fourth image, `ugv:android`, builds the operator console into an APK. It is
deliberately unrelated to the three above: a JDK and the Android SDK are dead
weight on a Jetson, and a Gradle build has no use for TensorRT.

```bash
./scripts/lib/platform.sh    # what am I, and why do you think so?
```

The L4T tag is read from the device rather than assumed, because a container
built against a different `r35.x` than the host driver gets a CUDA context that
fails at *runtime*, not at build time.

Why Humble on the Jetson but Jazzy on the Spark, and why that is affordable, is
argued in [`docker/Dockerfile.dgx`](docker/Dockerfile.dgx).

</details>

## Layout

```
UGV/
├── cad/                         the STEP the extrinsics were measured off
├── docs/                        architecture, algorithms, interfaces, decisions
├── docker/                      four Dockerfiles, one compose file
├── scripts/                     ugv.sh, plus setup/ and run/
└── ugv/                         ← the project
    ├── config/profiles/         per-device parameter overlays
    └── src/
        ├── low_level/           STM32 · PlatformIO (previous low level)
        │   ├── modules/         reusable libraries, include/<name>/ + src/
        │   ├── projects/        one PlatformIO project per module
        │   └── tests/           host tests — CMake, no board required
        └── high_level/          ROS 2 · colcon
            ├── ugv_msgs/        + TerrainAssessment, TerrainRegion
            ├── sensing/         ugv_fcu (CUAV V6X) · ugv_lidar · ugv_camera
            ├── localization/    FAST-LIO2 + robot_localization
            ├── perception/      ugv_semantics (VLM + SAM 3.1)
            ├── mapping/         ugv_terrain (the semantic elevation map)
            ├── navigation/      Nav2: Smac + MPPI
            ├── control/         ugv_gcs_bridge (GCS -> Teensy) · ugv_can_driver
            └── bringup/         autonomy.launch.py · semantic_terrain.launch.py
```

### Previous low level: STM32, one project per module

> Retired with the move to the CUAV V6X and the Teensy. Kept: it is the record
> of what the IMU, GNSS and EKF taught this project, and the host tests still run.

Each sensor is its own PlatformIO project, buildable and flashable on its own.

| Project | What it is for |
|---|---|
| [`gnss_rtk`](ugv/src/low_level/projects/gnss_rtk/) | The receiver, alone. Is it wired, powered, switched to UART, seeing satellites? |
| [`imu`](ugv/src/low_level/projects/imu/) | The IMU, alone. Turn it in your hand and watch the quaternion follow. |
| [`sensor_hub`](ugv/src/low_level/projects/sensor_hub/) | **The flight firmware.** Both sensors, fused, plus the command path and e-stop. |
| [`diag_uart_probe`](ugv/src/low_level/projects/diag_uart_probe/) | "Is anything on that wire, and at what baud?" Flash it when a sensor is silent. |

A project you can build in isolation is a project you can *bring up* in
isolation, and that is how sensor faults get found in minutes instead of
afternoons. What they do **not** have separately is the board, the toolchain or
the pinout — those are shared through [`modules/ugv_board`](ugv/src/low_level/modules/ugv_board/include/ugv_board/pinout.hpp) so four projects
cannot form four opinions about one vehicle.

## The link (previous low level)

The STM32 **is** a ROS 2 node. It builds `sensor_msgs/Imu`, `sensor_msgs/NavSatFix`
and `nav_msgs/Odometry` itself, and [micro-ROS](docs/microros.md) carries them
over the ST-LINK's virtual COM port — **the same USB cable that flashes it**.

There is no bridge node and no wire format. A `sensor_msgs/Imu` leaves the
firmware as a `sensor_msgs/Imu` and arrives as one, so there is nothing to keep
in step between two codebases and every ROS 2 tool works with no adapter.

The cost, stated plainly: the board's data needs the micro-ROS **agent** running.
`cat /dev/ttyACM0` shows binary frames, not something a human reads. The bring-up
firmwares (`imu`, `gnss_rtk`, `diag_uart_probe`) exist for that gap — they print
plain lines and need nothing at all.

Published by the **STM32 itself**, over micro-ROS on the one USB cable that also
flashes it. There is no bridge node and no wire format: standard ROS 2 types, so
`ros2 topic echo`, rviz, `ros2 bag` and foxglove all work with no adapter.

The odometry's **covariance** is the filter's own estimate of how wrong it is. It
grows visibly while the receiver is out and the solution is pure dead reckoning —
which is what lets a consumer tell a 30 cm fix from a 30 m one without knowing
anything about GNSS.

## Tests

```bash
./scripts/ugv.sh test
```

No hardware for any of them. They cover the logic that is wrong *silently*
when it is wrong — nothing crashes; the vehicle just does the wrong thing with
confidence.

| Suite | What it pins down |
|---|---|
| [`test_conversions`](ugv/src/high_level/sensing/ugv_fcu/test/test_conversions.py) | MAVLink NED/FRD → ROS ENU/FLU. Facing north is yaw +90°; nose up points the nose up; GNSS prefers the receiver's own accuracy, and the ellipsoid height over MSL. |
| [`test_channels`](ugv/src/high_level/control/ugv_gcs_bridge/test/test_channels.py) | The GCS bridge against a verbatim copy of the Pi's `listener.py`: identical Teensy packets and MANUAL_CONTROL over every gear/stick edge and 20 000 random packets. |
| [`test_semantics`](ugv/src/high_level/perception/ugv_semantics/test/test_semantics.py) | A VLM answer that should be rejected is; overlapping masks take the HIGHER risk; the novelty gate ignores a brightness change and catches a new scene. |
| [`test_terrain_map`](ugv/src/high_level/mapping/ugv_terrain/test/test_terrain_map.py) | A log is lethal, a 10° slope is not; no return is unknown, not free; canopy is not an obstacle; the roll bars are not mapped; the camera can add cost, never remove it. |
| [`test_ugv_can`](ugv/src/low_level/tests/test_ugv_can/) | Two chassis messages share a PGN; a paged message walks its PGN; charging current is negative because of an offset. Each is silent when wrong. |
| [`test_track_odometry`](ugv/src/low_level/tests/test_track_odometry/) | The tip diameter over-reads by 14%; a missing gearbox implies 168 km/h; a dropout must not be integrated as a timestep. |
| [`test_imu_transform`](ugv/src/low_level/tests/test_imu_transform/) | A module bolted in 5° nose-up leaks 0.855 m/s² of gravity into "acceleration". Asserts both that the raw error is that large, and that the conversion removes it. |
| [`test_ekf`](ugv/src/low_level/tests/test_ekf/) | Drives a known route and measures the error against the truth. |

The EKF suite is the one that answers *does fusing help?* — a filter that runs is
not a filter that works, and both failure modes are invisible on a map:

```
continuous GNSS
  raw GNSS error, rms            5.01 m
  fused position error, rms      2.52 m     (limit 5.01)  ok

10 s GNSS outage during the turn (tunnel / urban canyon)
  error during the outage, worst 2.10 m     (limit 25.00) ok
```

There is no object-detection suite any more, because there is no object
detection: the YOLO models and their decoder went when it became clear nothing
consumed them. Perception here is the VLM and SAM 3.1; what they must get right
— a table that parses, a risk image that composes, a projection onto the right
ground — is covered by the ugv_semantics and ugv_terrain tests (12 + 15).

## Verified on hardware

The CUAV V6X on the DGX's USB, 2026-11-26 (`fcu.sh --probe`):

```
autopilot  PX4 (GROUND_ROVER), mode LOITER, disarmed
hb yes | imu 99.9 Hz | att 99.9 Hz | gps 5.0 Hz | rpy_enu -0.8 0.9 92.3 | acc_flu -0.18 -0.13 9.80 | 3D 16sat -6.9350276,107.6503744 ±5.0m
```

| | |
|---|---|
| IMU + attitude | **100 Hz** — the node's SET_MESSAGE_INTERVAL; PX4's USB default was 74 Hz |
| GNSS | 5 Hz, 3D, 15–17 satellites, ±5.0 m from the receiver's own `h_acc` |
| Frames | pitch +0.9° predicts acc_x −0.15 m/s², measured −0.15; roll −0.8° predicts acc_y −0.14, measured −0.13 |

The previous low level, measured the same way: Nucleo-G474RE (ST-LINK V3E),
Yahboom MRA02 on USART3, DFRobot GNSS-RTK rover on USART1.

```
$ ros2 topic hz /ugv/imu/data
average rate: 24.997

$ ros2 topic echo /ugv/gnss/fix --qos-reliability best_effort --once
latitude: -6.9351788
longitude: 107.6502993
position_covariance: [8.85, 0.0, 0.0, 0.0, 8.85, 0.0, 0.0, 0.0, 35.4]
                                                                       └q └17 sats └hdop └2.97 m
```

| | |
|---|---|
| IMU | 23 Hz, **0 bad frames** over a 60 s soak, gravity 9.82 m/s² |
| GNSS | 1 Hz, 17 satellites, 2.97 m standalone (no RTK base present) |
| Fused | 23 Hz, filter `running`, σ 1.7–2.0 m |
| Worst loop | 125 ms — the e-stop latency floor, against a 300 ms timeout |

Two bugs that only real hardware found are written up in
[`ugv/src/low_level/README.md`](ugv/src/low_level/README.md): a blocking GNSS
read starving the IMU (nine bad frames a second), and a race in the baud sweep
that livelocked a perfectly working module at 1 Hz.

The high-level stack, measured the same way — at PT Pindad, on the vehicle:

| | |
|---|---|
| MID-360 | 10 Hz, 20 064 points per scan; its own IMU at 200 Hz |
| FAST-LIO2 | odometry at 10 Hz, map dense enough to drive off |
| Cosmos-Reason2-8B | **~4 s** per terrain table on the DGX, vLLM FP8 (9–14 s in BF16) |
| SAM 3.1 | **2.4–3.3 Hz**: backbone ~175 ms + ~37 ms per label, at 640 px |
| Cameras | 14.8 Hz each; two on one USB controller exceed its bandwidth |
| EKF (GNSS+IMU) | fused position within 2 cm of the raw fix |
| GNSS | −6.9350497, 107.6505123 · 1.23 m accuracy |

And the link, over Tailscale, exactly as the tablet sees it:

| | |
|---|---|
| Video | 11.2 fps, **1.89 Mbit/s**, 21 KiB per frame |
| `/cmd_vel` round trip | **10.0 Hz** against the 3.3 Hz the watchdog demands |
| Frame integrity | base64 decodes to a valid JPEG, SOI `ffd8` / EOI `ffd9` |

1.89 Mbit/s is the number that decides whether this works: a Starlink uplink is
1.5–2.5 Mbit/s, and the *uncompressed* topic is 640×480×3 at 30 fps — 220
Mbit/s. The console subscribes to `image_raw/compressed` and nothing else, and
that is not a preference.

## Safety

On the current vehicle the operator's commands reach the tracks through
[`ugv_gcs_bridge`](ugv/src/high_level/control/ugv_gcs_bridge/scripts/gcs_bridge_node.py),
and it keeps the same three rules the STM32 firmware did:

1. **No command, no motion.** 0.5 s without a GCS packet (or a fresh `/cmd_vel`)
   and the Teensy is told gear N, throttle 0, fire off — at 20 Hz, so it hears it.
   The V6X gets zeros. The turret holds where it is.
2. **E-stop does not self-clear.** `/ugv/estop` true stops everything until an
   explicit false.
3. **A malformed command is not a command.** A packet that does not parse, or
   has fewer than nine channels, is counted and ignored — it does not refresh
   the timeout.

The terrain map has its own: the camera's semantics can only **add** cost, so a
VLM that calls a log "trail" cannot make the log drivable.

The STM32 firmware's version, in [`command.cpp`](ugv/src/low_level/projects/sensor_hub/src/command.cpp), each written because of a specific failure:

1. **No command, no motion.** Silence longer than 300 ms brakes to zero and
   latches `link-timeout`. A host that crashes, a USB cable that falls out and a
   container being rebuilt are indistinguishable from the board's side, and all
   three must stop the vehicle rather than let the last velocity run forever.
2. **E-stop does not self-clear.** Releasing takes an explicit message. A stop
   that clears when its cause clears re-arms a vehicle nobody is standing next to.
3. **A malformed command is not a command.** It is acknowledged as rejected and
   does not refresh the timeout — otherwise a host emitting garbage at 50 Hz
   keeps the vehicle alive while commanding nothing coherent.

## Where to go next

- [**docs/howto.md**](docs/howto.md) — **how to run it, task by task**: the
  command, what you should see, and what to do when you don't
- [**docs/semantic_navigation.md**](docs/semantic_navigation.md) — the DGX
  stack: CUAV V6X, VLM + SAM 3.1, the semantic terrain map, and the GCS bridge
  that replaced the Raspberry Pi
- [**docs/images.md**](docs/images.md) — the three container bases, why the
  Jetson's is different, and what to do when the build stalls
- [**docs/autonomy.md**](docs/autonomy.md) — the eight-stage stack: FAST-LIO2,
  robot_localization, STVL, VLM + SAM 3.1, the terrain map, Nav2 Smac + MPPI
- [**docs/maps.md**](docs/maps.md) — offline maps: downloading an area, the two
  layers, and why tile count quadruples with zoom
- [**docs/microros.md**](docs/microros.md) — micro-ROS and ROS 2: the two links,
  every topic, the QoS, and how to add a message type
- [**docs/odometry.md**](docs/odometry.md) — how the differential-drive odometry is
  computed from the sprocket and the gearbox, and how to calibrate it
- [**docs/canbus.md**](docs/canbus.md) — which CAN transceiver to buy, why it must be
  isolated, and the 120 Ω trap
- [**docs/running.md**](docs/running.md) — running the previous (STM32) low
  level: the micro-ROS agent, each sensor on its own, the dashboard
- [**docs/algorithms.md**](docs/algorithms.md) — what to actually run on the Jetson, what to run on the
  Spark, and why they share one interface
- [**docs/architecture.md**](docs/architecture.md) — the frames, the topics, and who owns the TF tree
- [**docs/hardware.md**](docs/hardware.md) — every wire, and the two that cross over
- [**docs/interfaces.md**](docs/interfaces.md) — the ROS 2 contract each module publishes and consumes

## Provenance

The GNSS driver, the IMU decoder and the EKF were ported from
[`Vision_Pilot_CAN_Open`](https://github.com/) and carry its hard-won knowledge:
the DFRobot library's unapplied hemisphere, the MRA02's reverse-engineered frame
format, and the route test that is the only evidence either copy of the filter
works. The lineage is noted at the top of each file — not for credit, but because
knowing where a constant came from is what lets you decide whether it still
applies.

## License

MIT. See [LICENSE](LICENSE).
