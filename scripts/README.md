# scripts

Three folders, one entry point, twelve files. Every script does a whole job —
`run/imu.sh` flashes the board if it needs flashing, then shows you the data.

```
scripts/
├── ugv.sh          the daily driver: build · flash · test · shell · up
├── lib/            shared, sourced, never run
├── setup/          once per machine
└── run/            once per session
```

**Everything runs through Docker.** Nothing but Docker needs to be on the host —
not ROS, not PlatformIO, not a cross-compiler.

---

## First, once per machine

```bash
./scripts/setup/pc.sh          # laptop / workstation
./scripts/setup/jetson.sh      # Jetson Xavier NX
./scripts/setup/dgx.sh         # DGX Spark
```

Idempotent — safe to re-run, which matters because the `docker` group change
needs a logout in the middle and people re-run rather than remember where they
were.

## Then, every day

```bash
./scripts/ugv.sh               # shell in the right container for this machine
./scripts/ugv.sh build         # build the ROS 2 workspace
./scripts/ugv.sh test          # everything checkable without hardware
./scripts/run/vehicle.sh       # flash if needed, then bring the vehicle up
```

`ugv.sh` works out which of the three devices it is standing on and uses the
matching image, so one command works everywhere.

---

## `ugv.sh` — subcommands

| | |
|---|---|
| *(none)* | Shell inside the container |
| `build` | `colcon build` the workspace |
| `build firmware` | Build all four firmware projects |
| `flash <project>` | Build and flash one: `sensor_hub` · `gnss_rtk` · `imu` · `diag` |
| `test` | Host tests + package tests |
| `lint` | clang-format + shellcheck. `--fix` to reformat |
| `image` | Rebuild the container image |
| `up` / `down` | Run as a service that survives a power cut — for a deployed vehicle |
| `clean` | Drop build state. `--all` also drops images and caches |

Anything else is run inside the container: `./scripts/ugv.sh ros2 topic list`.

## `setup/`

| | |
|---|---|
| [`pc.sh`](setup/pc.sh) [`jetson.sh`](setup/jetson.sh) [`dgx.sh`](setup/dgx.sh) | One per device, from nothing to a working image. |
| [`docker.sh`](setup/docker.sh) | Docker Engine + the compose **plugin**, from upstream. Ubuntu's `docker.io` is usually old enough to lack it. |
| [`nvidia.sh`](setup/nvidia.sh) | GPU passthrough. Correctly does nothing on a Jetson — JetPack has its own runtime. |
| [`fetch_models.sh`](setup/fetch_models.sh) | **The neural networks.** SegFormer-B0 and YOLO11n, downloaded and exported to ONNX. Runs in the container. `--engine` builds TensorRT engines. |
| [`vendor_fastlio.sh`](setup/vendor_fastlio.sh) | Clone and build FAST-LIO2 — Node 1. Pinned to the **ROS2** branch; the default branch is the ROS 1 version. |
| [`convert_cad.sh`](setup/convert_cad.sh) | **STEP → a mesh in the URDF's frame.** Rotates SolidWorks' Y-up to REP-103 and drops the fasteners. |
| [`map_download.sh`](setup/map_download.sh) | **Map tiles for offline use.** Name a city or province; it counts the tiles, asks, then caches them for `gps.sh --offline`. |
| [`vendor_livox.sh`](setup/vendor_livox.sh) | Clone and build the Livox MID-360 driver at a pinned commit. No `sudo`. |
| [`starlink.sh`](setup/starlink.sh) | **Tailscale through Starlink's CGNAT.** `--check` reports direct-vs-relayed, latency and loss before you trust the link. |
| [`udev.sh`](setup/udev.sh) | `/dev/ugv_mcu`, a name that survives a reboot. |

<details>
<summary>Why the udev rule matters more than it looks</summary>

`/dev/ttyACM0` is stable right up until a second USB serial device appears or the
vehicle reboots in a different order — then the bringup opens the camera's
control port and fails with a timeout and no explanation.

The rule matches the **ST-LINK generation**, and there are six product ids in the
family. Matching only one is why a rule like this "stops working" when a
different board arrives: a Nucleo-G474RE is ST-LINK **V3E** (`0483:374e`), not
the V2-1 (`0483:374b`) that most examples list. All six are in the rule.

</details>

## `run/`

Each one flashes what it needs and then shows you the thing.

| | |
|---|---|
| [`dashboard.sh`](run/dashboard.sh) | **A live view of the board, in a terminal.** No ROS, no workspace, no X11 — it runs over ssh before anything is built. `--once` prints a plain-text snapshot for a log or a bug report. |
| [`vehicle.sh`](run/vehicle.sh) | **The one to run.** Flashes `sensor_hub` if needed, then the ROS 2 bridge. `--raw` to skip ROS entirely. |
| [`imu.sh`](run/imu.sh) | **The readings and a 3-D aircraft that turns with the sensor.** Turn the module; it must follow. `--no-gui` over ssh. |
| [`gps.sh`](run/gps.sh) | **The coordinates, and the fix on a map** — OSM or satellite, with search. Indoors expect `sats=0`: that is the sky. |
| [`camera_segmentation.sh`](run/camera_segmentation.sh) | **Capture, segmentation and drivable space, per camera.** `--list` first; a dropdown picks the index and checkboxes pick the views. Unticking a camera *closes the device* — an idle webcam still draws power. |
| [`lidar.sh`](run/lidar.sh) | **The driver and the point cloud in rviz2**, after checking the network — which is where it fails. |
| [`satellite.sh`](run/satellite.sh) | **rosbridge over Starlink**, for a phone or tablet. `--topics` shows what is worth sending and what would starve the e-stop. |
| [`tablet_teleop.sh`](run/tablet_teleop.sh) | **The operator console** — rosbridge plus the app itself, for a browser. |
| [`rviz.sh`](run/rviz.sh) | rviz2 with the vehicle's config. On the **laptop**, not the vehicle. |
| [`uros.sh`](run/uros.sh) | The micro-ROS agent on its own. **You should not need this** — the sensor scripts start it themselves. |
| [`localization.sh`](run/localization.sh) | **Nodes 1-2.** FAST-LIO2 + robot_localization → the TF tree Nav2 needs. |
| [`segmentation.sh`](run/segmentation.sh) | **Nodes 4-5.** SegFormer → a mask → the camera costmap layer. |
| [`navigation.sh`](run/navigation.sh) | **Nodes 3, 6-8.** STVL, costmap fusion, Smac Hybrid-A*, MPPI. |
| [`autonomy.sh`](run/autonomy.sh) | **All eight.** `--check` lists what is missing and stops. |
| [`can.sh`](run/can.sh) | Chassis CAN telemetry — battery, motors, faults. Receive only. |
| [`model.sh`](run/model.sh) | The vehicle in rviz. `--mesh` for the tessellated CAD. |
| [`teleop.sh`](run/teleop.sh) | Drive it by hand. `--joy` for a gamepad. |
| [`diagnose.sh`](run/diagnose.sh) | **"Something is wrong and I do not know what."** Start here. |

### `diagnose.sh` checks from the bottom up

Because that is the order the answers are useful in — a missing cable makes
every ROS symptom above it meaningless.

```
1  is the board plugged in?          lsusb, and is it a DATA cable?
2  did a serial device appear?       /dev/ugv_mcu or /dev/ttyACM*
3  can you open it?                  dialout group
4  is it transmitting?               bytes in 4 s
5  which firmware?                   micro-ROS, a bring-up build, or nothing
6  what do the sensors say?          the board's own status line
7  ROS 2                             workspace built? bridge running?
```

`--wiring` flashes the UART probe, which sweeps every candidate pin and baud and
prints a verdict in plain English — then repeats every five seconds, so you can
move a wire and watch the verdict change without reflashing.

---

## Writing a new one

Copy the closest existing script. The preamble is two lines:

```bash
#!/usr/bin/env bash
# One line saying what this does, blank comment line, then how to run it.
source "$(dirname "${BASH_SOURCE[0]}")/../lib/common.sh"
```

That gives you `heading` / `step` / `ok` / `warn` / `die`, the `UGV_*` paths,
`source_ros`, `find_mcu`, `in_container`, `need_cmd`, and — the one worth
knowing about — `ensure_firmware <project> <sentence> <device>`, which flashes
the board **only** if it is not already emitting the sentence you need.
Reflashing a board that is already correct wastes thirty seconds every time and
adds a power cycle to a vehicle that was working.

Colour is applied only when a terminal is attached, so piping to a log file gives
a log file rather than a file full of escape codes.
