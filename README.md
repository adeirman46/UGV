<div align="center">

# UGV

**A tracked unmanned ground vehicle that reads the terrain before it drives on it.**

A DGX Spark that owns the autonomy — LiDAR odometry, a VLM, SAM 3.1 and a GPU
terrain map — a CUAV V6X flight controller for the IMU and GNSS, and a Teensy
that drives the tracks.

[Quick start](#quick-start) · [**How do I…?**](docs/howto.md) · [**Missions**](docs/missions.md) · [Semantic navigation](docs/semantic_navigation.md) · [Scripts](scripts/README.md) · [**📱 Phone app (APK)**](#the-console-on-a-phone-apk)

</div>

---

## What this is

```
  Android GCS ──UDP 4210──┐                         ┌──UDP──► Teensy 4.1 ──► tracks, turret
  QGroundControl ◄─UDP 14550 relay─┐                │
                          ┌────────┴───────────────────────────────────────────┐
  CUAV V6X (PX4) ══USB═══ │  ugv_fcu          IMU 100 Hz · GNSS (read only)      │
    IMU · GNSS            │  ugv_gcs_bridge   the operator's sticks -> Teensy    │
  Livox MID-360 ═eth═════ │  FAST-LIO2        odom -> base_link                  │
  IMX900 camera ═usb═════ │  vlm_node ──► vLLM: Cosmos-Reason2   (slow, on change)│
                          │  risk_segmentation_node: SAM 3.1     (fast, ≤10 Hz)   │
  Starlink / 4G ═eth═════ │  ugv_terrain: elevation_mapping_cupy + risk -> cost   │
                          │  Nav2: Smac + MPPI on that costmap -> /cmd_vel        │
                          │                 DGX Spark · Ubuntu 24.04 · ROS 2 Jazzy│
                          └────────────────────────────────────────────────────────┘
```

**Two features drive every decision here:** real-time waypoint navigation with
obstacle avoidance, and return-to-home. The semantic stack — a VLM that names the
terrain, SAM 3.1 that finds it in the image, and a map that turns both into cost
— is what lets the first one work in forest and hill country, where the LiDAR
alone reads still water as flat ground. [docs/semantic_navigation.md](docs/semantic_navigation.md)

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
| see the semantic elevation map work, no hardware | `./scripts/run/system/terrain.sh --check` |
| run the stack on the simulator | `forest.sh --headless` · `fastlio2.sh --sim` · `terrain.sh --sim` |
| start the VLM and ask it about the camera | `./scripts/run/module/vlm.sh` |
| watch the VLM + SAM 3.1 on the camera, live | `./scripts/run/module/sam3.sh` |
| watch SAM 3.1 live on the camera | `./scripts/run/module/sam3.sh --live --labels person floor=0.1` |
| run the whole semantic terrain stack | `./scripts/run/system/semantic_terrain.sh` |
| drive from the Android GCS | `./scripts/run/operate/gcs_bridge.sh` |
| drive from the operator console (GCS), or run GPS missions | `./scripts/run/operate/gcs.sh`: the vehicle side and the console, one command — [docs/missions.md](docs/missions.md) |
| measure what the sticks do (needed for AUTO) | `./scripts/run/operate/drive.sh --calibrate` |
| save roads for a place with no signal | `./scripts/run/operate/mission.sh --fetch-osm LAT LON KM` |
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
| [`terrain.sh`](scripts/run/system/terrain.sh) | the semantic elevation map (elevation_mapping_cupy): `--check` with no hardware, `--sim` on the simulator |
| [`vlm.sh`](scripts/run/module/vlm.sh) | the VLM server (Cosmos-Reason2-8B, FP8), started and asked about a camera frame |
| [`sam3.sh`](scripts/run/module/sam3.sh) | the plan's semantic loop live on the camera: the VLM names the terrain, SAM 3.1 segments it |
| [`semantic_terrain.sh`](scripts/run/system/semantic_terrain.sh) | all of it: the terrain costmap Nav2 will read |
| [`tablet_teleop.sh`](scripts/run/operate/tablet_teleop.sh) | the operator console, for a phone or tablet |
| [`rviz.sh`](scripts/run/inspect/rviz.sh) | the whole stack, in rviz2 |

<div align="center">

| | |
|:--:|:--:|
| <img src="docs/img/camera_gui.png" width="380"> | <img src="docs/img/sam3_live.png" width="380"> |
| `camera.sh` — raw | `sam3.sh` — the VLM's labels, segmented by SAM 3.1 |
| <img src="docs/img/lidar_rviz.png" width="380"> | <img src="docs/img/fastlio2_rviz.png" width="380"> |
| `lidar.sh` — MID-360, 20k points at 10 Hz | `fastlio2.sh` — odometry and the map |
| <img src="docs/img/terrain_sim.png" width="380"> | <img src="docs/img/tablet_console.png" width="380"> |
| `terrain.sh --sim` — elevation_mapping_cupy's costmap, simulated forest | `tablet_teleop.sh` — the operator console |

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

`teleop.sh` publishes `/cmd_vel` from a keyboard or gamepad: the simulator
drives on it. On the vehicle, `/cmd_vel` (Nav2, AUTO) and the operator console's
remote (MANUAL) reach the tracks through **`ugv_drive` and the drive Teensy**
(`scripts/low_level_control/RE_UGV_UART/combined`), with the RC remote always able
to take over — [docs/missions.md](docs/missions.md). That replaces the plan's
MAVROS → V6X OFFBOARD path: the V6X is GPS + IMU only.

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
operator is gone.

### The operator console (GCS)

The desktop console with the remote's sticks and map missions:
[`ugv/tools/gcs/`](ugv/tools/gcs/), an HTML / CSS / JS page (Leaflet) in a Qt
WebEngine window, over the same rosbridge. One command starts it **and** the
vehicle side it talks to:

```bash
./scripts/run/operate/gcs.sh                   # the whole vehicle (autonomy.sh) + the console
./scripts/run/operate/gcs.sh --teleop          # lighter: drive, missions, front camera, V6X, rosbridge
./scripts/run/operate/gcs.sh --host 100.x.y.z  # the console alone, for a vehicle running elsewhere
./scripts/run/operate/gcs.sh --fullscreen      # console options pass through (--mode, --joystick, ...)
```

The first run sets up the console's Python in `ugv/tools/gcs/.venv` (~250 MB, no
sudo). The vehicle side runs in the container, its output in
`~/.cache/ugv/gcs/vehicle.log`; if a drive node or rosbridge already runs, it is
used as it is. Closing the console window (or Ctrl-C) stops what the script
started, and the drive Teensy gives the tracks back to the remote. What the
console does: [ugv/tools/gcs/README.md](ugv/tools/gcs/README.md); missions:
[docs/missions.md](docs/missions.md).

### The console on a phone (APK)

**Download: [`dist/pindad_ugv_gcs.apk`](dist/pindad_ugv_gcs.apk)** (5 MB, Android 7 or newer). It is the
console above on a phone: the cameras (FRONT, REAR, ZOOM with its zoom / focus buttons, IMX900), the map and
missions, the sticks, **E-STOP**, the **4G / STARLINK** switch, and **DRONE** mode: the SJRC drones (D1, D2, both
together), flown through the DGX over Tailscale (below).

Installing it, once per phone:

1. **Tailscale** on the phone (Play Store), signed in to the vehicle's tailnet: the account the DGX
   (`edgexpert-9fcb`, 100.65.48.79) is on. A teammate with their own Tailscale account: the owner shares the DGX
   with them (Tailscale admin console → Machines → `edgexpert-9fcb` → Share).
2. **The APK onto the phone**: open the file above on GitHub and tap *Download raw file*; or, from the DGX,
   `tailscale file cp dist/pindad_ugv_gcs.apk <phone-name>:` (Taildrop: it lands in the phone's Downloads;
   once per machine first: `sudo tailscale set --operator=$USER`).
3. **Install**: tap it in Downloads; Android asks to allow *Install unknown apps* for the browser / file
   manager: allow it. An older "UGV" app on the phone (the tablet app, same app id, another signature) must be
   uninstalled first.
4. **Open "UGV"**: it connects to the DGX at `100.65.48.79` by itself (Settings → Address to change it). It runs
   landscape and keeps the screen on.

On the vehicle it needs rosbridge (started by `gcs.sh`, `autonomy.sh` or `mission.sh`), and for the 4G /
STARLINK buttons the gateway switcher (`sudo ./scripts/setup/machine/gateway_switcher.sh --wifi wlP9s9`: the
DGX's Wi-Fi joins Starlink's `UGV` or the 4G router's `Tselhome-1837`).

**DRONE mode** needs the drone link on the DGX, which the boot service starts with the UGV's stack (`autonomy.sh`;
`--no-drones` leaves it out); by hand: `./scripts/run/module/drone_link.sh --background` (the drone ground
station, `~/Reverse-Engineer-Drone-SJRC-F22S2`, holding the drones' ESP32-P4 bridges on 192.168.50.2 and .4;
`--status`, `--stop`, `--sim`). What it does: [ugv/tools/gcs/README.md, DRONE mode](ugv/tools/gcs/README.md#drone-mode).

After a change to the console (`ugv/tools/gcs/web/`), the APK is rebuilt on the DGX in a second, no Android SDK:
`python3 ugv/tools/android/build_gcs_apk.py`. It is signed with the key in `~/.config/ugv/android/`: keep that
folder, or the next APK will not install over this one.

### The autonomy stack

The plan's pipeline, stages A–E: FAST-LIO2 + GPS → the VLM → SAM 3.1 → the
semantic elevation map → Nav2 Smac + MPPI. Bring them up one at a time on a new
vehicle — a fault in a whole-vehicle launch has every node as a suspect.

```bash
./scripts/run/module/vlm.sh                  # B: the VLM server (once; it stays up)
./scripts/run/module/sam3.sh                 # B+C: does the VLM name the terrain, does SAM find it?
./scripts/run/system/localization.sh         # A: FAST-LIO2 + robot_localization (GPS)
./scripts/run/system/terrain.sh --check      # D: the semantic elevation map, no hardware
./scripts/run/system/semantic_terrain.sh     # A-D: the terrain costmap (FAST-LIO2, V6X, camera, SAM 3.1, GCS bridge)
./scripts/run/system/navigation.sh           # E: Nav2 — Smac Hybrid-A* + MPPI on that costmap
./scripts/run/system/autonomy.sh             # all of it
./scripts/run/system/autonomy.sh --check     # what is missing, then stop
./scripts/run/operate/drive.sh               # the tracks: the console's remote / Nav2 -> the drive Teensy
./scripts/run/operate/mission.sh             # GPS missions (OSM roads, off-road) + rosbridge for the console
```

The map is **elevation_mapping_cupy** (ETH), vendored at a pin and used as a
library: its GPU height filter, and the camera's risk fused into its semantic
(MEM) layer. Cost = max(geometric, semantic) — slope, step and roughness against
the vehicle's limits, the camera's risk on top and never below — and no LiDAR
return is unknown, not free. It is the costmaps' only obstacle source.

On the simulator — a Gazebo forest with the same URDF and the same topics:

```bash
./scripts/run/sim/forest.sh --headless
./scripts/run/system/fastlio2.sh --sim --no-gui
./scripts/run/system/terrain.sh --sim
```

The LiDAR and the camera hang on the rear roll bar, as the plan has them: the
MID-360 upside down 2 m up, the IMX900 3 cm above it, the CCTV camera 15 cm
below. The URDF holds the mount, and everything else is derived from it.
Measure it once it is on:

```bash
./scripts/run/module/lidar.sh --mount-check   # height and tilt, from the ground
./scripts/run/module/camera.sh --calibrate    # the lens, with a checkerboard
```

Explained in [docs/semantic_navigation.md](docs/semantic_navigation.md)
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
./scripts/setup/assets/vendor_fastlio.sh            # once: FAST-LIO2
./scripts/setup/assets/vendor_elevation_mapping.sh  # once: elevation_mapping_cupy (+ the CuPy wheel)
./scripts/setup/assets/fetch_semantic_models.sh     # once: SAM 3.1 + Cosmos-Reason2-8B
```

Nothing but **Docker** needs to be installed on the host. Not ROS, not CUDA,
not a cross-compiler. The machine that wrote this had ROS Humble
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
├── docs/                        how-to, the semantic navigation design, decisions
├── docker/                      the Dockerfiles, one compose file
├── scripts/                     ugv.sh, plus setup/ and run/
└── ugv/                         ← the project
    ├── config/rviz/             the rviz views
    ├── tests/                   the geometry check: one number, many files
    └── src/high_level/          ROS 2 · colcon
        ├── ugv_msgs/            TerrainAssessment, TerrainRegion
        ├── description/         the URDF: hull, tracks, the rear hoop and its sensors
        ├── sensing/             ugv_fcu (CUAV V6X) · ugv_lidar · ugv_camera
        ├── localization/        A: FAST-LIO2 (vendored) + robot_localization
        ├── perception/          B+C: ugv_semantics (VLM + SAM 3.1)
        ├── mapping/             D: ugv_terrain (elevation_mapping_cupy, vendored)
        ├── navigation/          E: Nav2 — Smac + MPPI · ugv_mission (OSM / off-road missions)
        ├── control/             ugv_drive (console + Nav2 -> drive Teensy) · ugv_gcs_bridge (GCS -> Teensy)
        ├── simulation/          Gazebo: the same URDF, the same topics
        └── bringup/             autonomy.launch.py · semantic_terrain.launch.py
```

Vendored source (`*/vendor/`) is cloned at a pin by
`scripts/setup/assets/vendor_*.sh` and never committed: the `.repos` file next to
it says which commit, and why that branch.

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
| [`test_channels`](ugv/src/high_level/control/ugv_gcs_bridge/test/test_channels.py) | The GCS bridge against a verbatim copy of the Pi's `listener.py`: identical Teensy packets over every gear/stick edge and 20 000 random packets. |
| [`test_semantics`](ugv/src/high_level/perception/ugv_semantics/test/test_semantics.py) | A VLM answer that should be rejected is; overlapping masks take the HIGHER risk; the novelty gate ignores a brightness change and catches a new scene. |
| [`test_emc_map`](ugv/src/high_level/mapping/ugv_terrain/test/test_emc_map.py) | elevation_mapping_cupy on the GPU: an obstacle lands where it is, not where its mirror is; the camera's risk lands on the side it saw it; canopy is not an obstacle and a hoop-height branch is; the upside-down MID-360 maps the world, not the vehicle; the deck hides the ground ahead from the camera. |
| [`test_projection_cost`](ugv/src/high_level/mapping/ugv_terrain/test/test_projection_cost.py) | A log is lethal, a 10° slope is not; no return is unknown, not free; the camera can add cost, never remove it; the lens model matches OpenCV to 0.1 px. |
| [`test_urdf_geometry`](ugv/src/high_level/mapping/ugv_terrain/test/test_urdf_geometry.py) | The rear-hoop mount as the URDF says it, and the FAST-LIO2 TF bridge with the LiDAR upside down. |
| [`test_drive`](ugv/src/high_level/control/ugv_drive/test/test_drive.py) | The drive Teensy's status line (with the remote's own sticks); the console's remote sticks taken as the radio's; `/cmd_vel` through the calibration (dead band, saturation, pivot hysteresis); never a gear change with a speed stick up. |
| [`test_mission`](ugv/src/high_level/navigation/ugv_mission/test/test_mission.py) | GPS ↔ map; OSM routes with waypoints at junctions and turns, off-road legs, the offline cache; off-road A* round a wall and replanning as it grows; the sub-goal takes the gap and the dry way round. |
| [`test_autonomous`](scripts/low_level_control/RE_UGV_UART/alt_codes/combined_teensy/test_autonomous.cpp) | The drive firmware on a PC: the remote always wins, the DGX cannot take the drive back by itself, its speed and steering caps hold; a 300 000-frame fuzz. |
| [`test_geometry_consistency`](ugv/tests/test_geometry_consistency.py) | The same number in the URDF, Nav2, the terrain map and FAST-LIO2 agrees. |

`./scripts/run/system/terrain.sh --check` is the end-to-end one: the map node
itself, fed what the rear-hoop sensors would send, checked on the costmap it
publishes.

There is no object-detection suite any more, because there is no object
detection: the YOLO models and their decoder went when it became clear nothing
consumed them. Perception here is the VLM and SAM 3.1; what they must get right
— a table that parses, a risk image that composes, a projection onto the right
ground — is covered by the ugv_semantics and ugv_terrain tests (12 + 34).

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

The high-level stack, measured the same way — at PT Pindad, on the vehicle:

| | |
|---|---|
| MID-360 | 10 Hz, 20 064 points per scan; its own IMU at 200 Hz |
| FAST-LIO2 | odometry at 10 Hz, map dense enough to drive off |
| Cosmos-Reason2-8B | **~4 s** per terrain table on the DGX, vLLM FP8 (9–14 s in BF16) |
| SAM 3.1 | **2.4–3.3 Hz**: backbone ~175 ms + ~37 ms per label, at 640 px |
| Cameras | 14.8 Hz each; two on one USB controller exceed its bandwidth |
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
and it keeps three rules:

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

## Where to go next

- [**docs/howto.md**](docs/howto.md) — **how to run it, task by task**: the
  command, what you should see, and what to do when you don't
- [**docs/semantic_navigation.md**](docs/semantic_navigation.md) — the plan's
  stack on the DGX: CUAV V6X, VLM + SAM 3.1, the semantic elevation map on
  elevation_mapping_cupy, the rear-hoop sensor mount, and the GCS bridge that
  replaced the Raspberry Pi
- [**docs/autonomy.md**](docs/autonomy.md) — the stages A–E one by one: FAST-LIO2,
  robot_localization, VLM + SAM 3.1, the terrain map, Nav2 Smac + MPPI
- [**docs/images.md**](docs/images.md) — the container bases, why the Jetson's
  is different, and what to do when the build stalls
- [**docs/network.md**](docs/network.md) — the link: rosbridge over Tailscale,
  and why DDS stays on the machine
- [**docs/ugv.pdf**](docs/ugv.pdf) — the LaTeX manual. **Out of date**: it still
  describes the STM32 low level and the voxel layer.

## Provenance

The GCS bridge is a port of the Raspberry Pi's `listener.py`, tested line for
line against the original; the semantic map is elevation_mapping_cupy (ETH,
MIT-licensed), vendored at a pin. The lineage is noted at the top of each file —
not for credit, but because knowing where a constant came from is what lets you
decide whether it still applies.

## License

MIT. See [LICENSE](LICENSE).
