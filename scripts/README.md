# scripts

> **Task by task — "I want to…" → which script, what you should see — is in
> [docs/howto.md](../docs/howto.md).** This page lists every script by where it
> lives.

Two trees. `setup/` is what you run once per machine; `run/` is what you run
every day.

```
setup/
├── machine/    once per computer      pc jetson dgx docker nvidia udev starlink
└── assets/     things to fetch/build  vendor_livox vendor_fastlio vendor_elevation_mapping
                                       fetch_semantic_models convert_cad
run/
├── module/     ONE subsystem, alone   fcu lidar camera vlm sam3 model vehicle_bus
├── system/     several, together      fastlio2 localization terrain semantic_terrain
│                                      navigation autonomy camera_autonomous
├── operate/    driving it             gcs gcs_phone drive mission teleop tablet_teleop gcs_bridge
├── inspect/    looking at it          rviz map
└── sim/        without a vehicle      forest
```

## Why module/ and system/ are separate

This is the split that matters, and it is a debugging strategy rather than
tidiness.

A `module/` script brings up **one** subsystem and nothing else. When it works,
that subsystem works: the sensor is plugged in, its driver runs, its topic
publishes, its frame is right. When it fails there is exactly one suspect.

A `system/` script brings up several at once. A launch of many nodes that shows
nothing has many suspects, and finding which one takes longer than starting
again from `module/`.

**On a new vehicle, or after anything changes, go up the tree — never start at
the top.** `module/lidar.sh` before `system/fastlio2.sh` before
`system/terrain.sh` before `system/autonomy.sh`. Each step adds one thing.

## Everything runs in Docker

Nothing but Docker is needed on the machine. Every script here relays itself
into the container — `HOST=1` opts out, for a machine with a full local ROS
install — so the same command behaves identically on a laptop, a Jetson and a
DGX.

`scripts/ugv.sh` is the way in: `build`, `test`, `image`, `docs`, `shell`.

## setup/machine

| | |
|---|---|
| [`pc.sh`](setup/machine/pc.sh) | A laptop or workstation from nothing. **Start here.** |
| [`jetson.sh`](setup/machine/jetson.sh) | Jetson Xavier NX, on the vehicle. |
| [`dgx.sh`](setup/machine/dgx.sh) | DGX Spark: docker, GPU runtime, the NGC-based image; `--models` for the weights. |
| [`gateway_switcher.sh`](setup/machine/gateway_switcher.sh) | Starlink ↔ 4G (VLAN 10 / 20 on one port) with failover, as a service; the console's 4G / STARLINK buttons go to it. `--dry-run` first, `--run` in a terminal, `--status`. |
| [`docker.sh`](setup/machine/docker.sh) | Docker Engine and the compose plugin. |
| [`nvidia.sh`](setup/machine/nvidia.sh) | Let containers see the GPU. |
| [`udev.sh`](setup/machine/udev.sh) | Serial names that survive a reboot, and multicast on loopback for ROS 2 discovery. |
| [`starlink.sh`](setup/machine/starlink.sh) | Sign in to the Tailscale mesh. Once per machine — after that `tablet_teleop.sh` brings the mesh up itself. |

## setup/assets

| | |
|---|---|
| [`vendor_livox.sh`](setup/assets/vendor_livox.sh) | The MID-360 driver and its SDK. |
| [`vendor_fastlio.sh`](setup/assets/vendor_fastlio.sh) | FAST-LIO2, at its pin, patched to C++17 for Jazzy. |
| [`vendor_elevation_mapping.sh`](setup/assets/vendor_elevation_mapping.sh) | elevation_mapping_cupy, at its pin; and the CuPy wheel for the image, in parallel ranges. |
| [`convert_cad.sh`](setup/assets/convert_cad.sh) | STEP → the mesh the URDF draws. |
| [`fetch_semantic_models.sh`](setup/assets/fetch_semantic_models.sh) | SAM 3.1 + the VLM, resumable, over a bad link. |

## run/module — one thing at a time

| | |
|---|---|
| [`fcu.sh`](run/module/fcu.sh) | The CUAV V6X: IMU + GNSS on ROS 2, QGroundControl relayed. Sets the PX4 parameters a GPS needs by itself (no QGC; it reboots the V6X once if it changed one), and says in words what the GPS lacks. `--probe` needs no ROS. |
| [`vehicle_bus.sh`](run/module/vehicle_bus.sh) | The UGV's own dashboard over RS485 (the USB485 adapter, decoded as `RE.py live` does): speed, gear, battery, mileage, lock on `/ugv/vehicle/status`. `--replay LOG` needs no UGV; `--log` keeps the raw bus. One program per adapter. |
| [`vlm.sh`](run/module/vlm.sh) | The VLM server (vLLM + Cosmos-Reason2-8B, FP8), started and asked about a camera frame. |
| [`sam3.sh`](run/module/sam3.sh) | The VLM + SAM 3.1 live on the camera, in one OpenCV window. `--frame` (no display), `--sample`, or a photo. |
| [`lidar.sh`](run/module/lidar.sh) | The MID-360, after checking the network — which is where it fails. The cloud in rviz is drawn in `base_link`, upright (the sensor hangs upside down). `--setup-net`: 192.168.1.5 on its port, permanently (on the DGX: a second address in `pindad-bridge` on `enP7s7`). `--mount-check`: its height and tilt on the rear hoop. |
| [`camera.sh`](run/module/camera.sh) | The cameras on ROS 2 + a window (raw, SAM 3.1 risk). `--list` first; `--calibrate` for the lens. |
| [`model.sh`](run/module/model.sh) | The URDF in rviz. `--mesh` for the CAD, `--pick` to click a mount position and get its `<origin>` line. |

## run/system — several together

| | |
|---|---|
| [`fastlio2.sh`](run/system/fastlio2.sh) | A — LiDAR-inertial odometry. `--save-map` records the cloud; `--sim` runs on the simulator. |
| [`localization.sh`](run/system/localization.sh) | A — odometry, plus where that odometry is on Earth (GPS fusion). |
| [`terrain.sh`](run/system/terrain.sh) | D — the semantic elevation map on elevation_mapping_cupy. `--check`: end to end, no hardware. `--test`: the GPU tests. `--sim`: on the simulator. |
| [`camera_autonomous.sh`](run/system/camera_autonomous.sh) | B–C — `vlm.sh --serve` (the VLM server, started if needed), then `sam3.sh`: SAM 3.1 live on the camera, prompted by the VLM. `--frame` without a window. |
| [`semantic_terrain.sh`](run/system/semantic_terrain.sh) | A–D — FAST-LIO2 + V6X + camera + VLM/SAM 3.1 + the terrain costmap + the GCS bridge. |
| [`navigation.sh`](run/system/navigation.sh) | E — Nav2: Smac Hybrid-A* + MPPI on the terrain costmap. |
| [`autonomy.sh`](run/system/autonomy.sh) | A–E, all of it. Bring the stages up one at a time first. |

## run/operate

| | |
|---|---|
| [`drive.sh`](run/operate/drive.sh) | The tracks from the DGX: the console's joystick (MANUAL) and Nav2 (AUTO) -> the drive Teensy. `--check`, `--calibrate`. |
| [`mission.sh`](run/operate/mission.sh) | GPS missions (OSM roads, off-road) + rosbridge for the console. `--fetch-osm` for offline roads. |
| [`teleop.sh`](run/operate/teleop.sh) | `/cmd_vel` from the keyboard, or `--joy` for a gamepad. |
| [`gcs.sh`](run/operate/gcs.sh) | The operator console (ugv/tools/gcs) **and** the vehicle side it needs (autonomy.sh, or `--teleop`), one command. Closing the console stops both. |
| [`gcs_phone.sh`](run/operate/gcs_phone.sh) | The console (ugv/tools/gcs) on a phone, over Tailscale: serves its page on the DGX's Tailscale address (:8090). The vehicle side must run already. |
| [`tablet_teleop.sh`](run/operate/tablet_teleop.sh) | Cameras, model, bridge and the older tablet page — for a phone or tablet. |
| [`gcs_bridge.sh`](run/operate/gcs_bridge.sh) | The Android GCS -> Teensy (UDP), as the Raspberry Pi did it — but it stops on silence. |

> Closing the teleop window **stops the vehicle**: whatever consumes `/cmd_vel`
> stops on silence, and a host that crashed and a window that was closed look
> identical from the vehicle's side.

## run/inspect

| | |
|---|---|
| [`rviz.sh`](run/inspect/rviz.sh) | rviz2 with the vehicle's config, for watching a running stack. |
| [`map.sh`](run/inspect/map.sh) | A FAST-LIO2 recording from `outputs/`. `--list` shows what there is. |

## run/sim

| | |
|---|---|
| [`forest.sh`](run/sim/forest.sh) | The vehicle in Gazebo (Fortress or Harmonic): sloping terrain, trees, rocks, buildings, moving animals. `--headless` for no window. |
