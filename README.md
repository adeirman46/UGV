<div align="center">

# UGV

**An unmanned ground vehicle, split cleanly in two.**

A microcontroller that owns the sensors and the e-stop, a computer that owns the
autonomy, and one checksummed serial link between them that both sides compile
from the same source file.

[Quick start](#quick-start) · [Architecture](docs/architecture.md) · [Algorithms](docs/algorithms.md) · [Hardware](docs/hardware.md) · [Interfaces](docs/interfaces.md)

</div>

---

## What this is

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

**Two features drive every decision here:** real-time waypoint navigation with
obstacle avoidance, and return-to-home. Everything else is in service of those.

## Quick start

One command, on any of the three devices. It works out which one it is standing
on and does the right thing.

```bash
git clone https://github.com/adeirman46/UGV UGV && cd UGV

./scripts/setup/machine/pc.sh      # once per machine: docker, gpu, udev, image
./scripts/ugv.sh test      # host tests — no hardware, no ROS install needed
./scripts/ugv.sh build     # build the ROS 2 workspace
./scripts/ugv.sh           # drop into a shell inside the container
```

With hardware attached — **one USB cable** from the Nucleo to the laptop, Jetson
or DGX does both the flashing and the ROS 2 link:

```bash
sudo ./scripts/setup/machine/udev.sh   # once per machine: /dev/ugv_mcu
./scripts/ugv.sh flash sensor_hub
ros2 topic list
```

### Looking at it

Each of these starts the agent itself and opens a window. Nothing to run first.

| | |
|---|---|
| [`run/dashboard.sh`](scripts/run/inspect/dashboard.sh) | everything, in a terminal. No X11, so it works over ssh |
| [`run/imu.sh`](scripts/run/module/imu.sh) | the readings, and a 3-D aircraft that turns with the sensor |
| [`run/gps.sh`](scripts/run/module/gps.sh) | the coordinates, and the fix on a map — OSM or satellite |
| [`run/camera_segmentation.sh`](scripts/run/module/camera_segmentation.sh) | any camera, raw · segmentation · drivable, per device |
| [`run/lidar.sh`](scripts/run/module/lidar.sh) | the driver, and the MID-360 point cloud in rviz2 |
| [`run/fastlio2.sh`](scripts/run/system/fastlio2.sh) | LiDAR-inertial odometry and the map it builds |
| [`run/ekf_gps_imu.sh`](scripts/run/system/ekf_gps_imu.sh) | GNSS and IMU fused, on a map, with the coordinates |
| [`run/tablet_teleop.sh`](scripts/run/operate/tablet_teleop.sh) | the operator console, for a phone or tablet |
| [`run/rviz.sh`](scripts/run/inspect/rviz.sh) | the whole stack, in rviz2 |

<div align="center">

| | |
|:--:|:--:|
| <img src="docs/img/imu_gui.png" width="380"> | <img src="docs/img/gps_gui.png" width="380"> |
| `imu.sh` — attitude, live | `gps.sh` — the fix, on OSM |
| <img src="docs/img/camera_gui.png" width="380"> | <img src="docs/img/segmentation_gui.png" width="380"> |
| `camera_segmentation.sh` — raw | the same frame, 150 ADE20K classes |
| <img src="docs/img/lidar_rviz.png" width="380"> | <img src="docs/img/fastlio2_rviz.png" width="380"> |
| `lidar.sh` — MID-360, 20k points at 10 Hz | `fastlio2.sh` — odometry and the map |
| <img src="docs/img/ekf_gps_imu.png" width="380"> | <img src="docs/img/tablet_console.png" width="380"> |
| `ekf_gps_imu.sh` — GNSS + IMU fused | `tablet_teleop.sh` — the operator console |

</div>

### When one is not working

```bash
./scripts/run/module/imu.sh --no-gui     # the numbers alone, over ssh
./scripts/run/module/gps.sh --raw        # the receiver's own sentences, no ROS at all
./scripts/run/module/camera_segmentation.sh --list   # which /dev/video* can capture
./scripts/run/module/lidar.sh --check    # the MID-360's network, first
./scripts/run/inspect/diagnose.sh         # when you do not know what is wrong
```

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
./scripts/run/operate/teleop.sh       # keyboard; --joy for a gamepad
./scripts/run/operate/vehicle.sh      # flash if needed, then the agent
```

> Closing the teleop window **stops the vehicle**. The firmware brakes after
> 300 ms with no `/cmd_vel`, and a host that crashed and a window that was closed
> look identical from the board's side — both must stop it.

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
contract, not a choice: to the firmware silence does not mean "hold still", it
means the operator is gone — and it is right about that.

### The autonomy stack

Eight nodes. Bring them up one at a time on a new vehicle — a fault in an
eight-node launch has eight suspects.

```bash
./scripts/run/system/localization.sh   # 1 FAST-LIO2 + 2 robot_localization
./scripts/run/module/camera_segmentation.sh   # 4 SegFormer + 5 ground projection
./scripts/run/system/navigation.sh     # 3 STVL + 6 costmap + 7 Smac + 8 MPPI
./scripts/run/system/autonomy.sh       # all of it
./scripts/run/system/autonomy.sh --check     # what is missing, then stop
./scripts/run/module/can.sh            # chassis telemetry: battery, motors, faults
```

Explained node by node in [docs/autonomy.md](docs/autonomy.md).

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
./scripts/setup/assets/fetch_models.sh          # SegFormer-B0 → ONNX (committed, 1.3 MB)
./scripts/setup/assets/fetch_models.sh --engine # ...and TensorRT engines
```

Runs **in the container** — torch, transformers, onnx and trtexec are all in the
image, so it behaves identically on the laptop, the Jetson and the DGX.

### Before you go somewhere without signal

```bash
./scripts/setup/assets/vendor_livox.sh              # once: the LiDAR driver
./scripts/setup/assets/map_download.sh "Bandung"    # map tiles for offline use
./scripts/run/module/gps.sh --offline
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
        ├── low_level/           STM32 · PlatformIO
        │   ├── modules/         reusable libraries, include/<name>/ + src/
        │   ├── projects/        one PlatformIO project per module
        │   └── tests/           host tests — CMake, no board required
        └── high_level/          ROS 2 · colcon
            ├── ugv_msgs/
            ├── sensing/
            ├── localization/  perception/  mapping/
            └── planning/  control/  safety/  comms/
```

### Low level — one project per module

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

## The link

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

Three suites, a tenth of a second, no hardware. They cover the three pieces of
logic that are wrong *silently* when they are wrong.

| Suite | What it pins down |
|---|---|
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
consumed them. Perception here is semantic segmentation, and what it needs to be
right about — the class palette and the ground projection — is checked where it
runs, not in a unit test over a tensor layout.

## Verified on hardware

Not a plan — measured on the reference vehicle: Nucleo-G474RE (ST-LINK V3E),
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
| SegFormer-B0 | **6.5 ms** on CUDA via onnxruntime, 150 ADE20K classes |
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

Three rules, in [`command.cpp`](ugv/src/low_level/projects/sensor_hub/src/command.cpp), each written because of a specific failure:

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

- [**docs/images.md**](docs/images.md) — the three container bases, why the
  Jetson's is different, and what to do when the build stalls
- [**docs/autonomy.md**](docs/autonomy.md) — the eight-node stack: FAST-LIO2,
  robot_localization, STVL, SegFormer, Nav2 Smac + MPPI, and how to bring it up
- [**docs/maps.md**](docs/maps.md) — offline maps: downloading an area, the two
  layers, and why tile count quadruples with zoom
- [**docs/microros.md**](docs/microros.md) — micro-ROS and ROS 2: the two links,
  every topic, the QoS, and how to add a message type
- [**docs/odometry.md**](docs/odometry.md) — how the differential-drive odometry is
  computed from the sprocket and the gearbox, and how to calibrate it
- [**docs/canbus.md**](docs/canbus.md) — which CAN transceiver to buy, why it must be
  isolated, and the 120 Ω trap
- [**docs/running.md**](docs/running.md) — **how to actually run it**: the terminal
  dashboard, each sensor on its own, rviz2, and which one to reach for when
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
