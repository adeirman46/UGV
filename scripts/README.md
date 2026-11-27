# scripts

> **Task by task — "I want to…" → which script, what you should see — is in
> [docs/howto.md](../docs/howto.md).** This page lists every script by where it
> lives. Scripts marked *STM32 only* drove the previous low level and need the
> Nucleo plugged in.

Two trees. `setup/` is what you run once per machine; `run/` is what you run
every day.

```
setup/
├── machine/    once per computer      pc jetson dgx docker nvidia udev starlink
└── assets/     things to fetch/build  vendor_livox vendor_fastlio fetch_semantic_models
                                       convert_cad map_download
run/
├── module/     ONE subsystem, alone   fcu lidar camera vlm sam3 can uros model
├── system/     several, together      fastlio2 ekf_gps_imu localization voxel
│                                      navigation autonomy
├── operate/    driving it             vehicle teleop tablet_teleop
├── inspect/    looking at it          dashboard diagnose rviz map
└── sim/        without a vehicle      forest
```

## Why module/ and system/ are separate

This is the split that matters, and it is a debugging strategy rather than
tidiness.

A `module/` script brings up **one** subsystem and nothing else. When it works,
that subsystem works: the sensor is plugged in, its driver runs, its topic
publishes, its frame is right. When it fails there is exactly one suspect.

A `system/` script brings up several at once. An eight-node launch that shows
nothing has eight suspects, and finding which one takes longer than starting
again from `module/`.

**On a new vehicle, or after anything changes, go up the tree — never start at
the top.** `module/lidar.sh` before `system/fastlio2.sh` before
`system/voxel.sh` before `system/autonomy.sh`. Each step adds one thing.

## Everything runs in Docker

Nothing but Docker is needed on the machine. Every script here relays itself
into the container — `HOST=1` opts out, for a machine with a full local ROS
install — so the same command behaves identically on a laptop, a Jetson and a
DGX.

`scripts/ugv.sh` is the way in: `build`, `test`, `flash`, `docs`, `shell`.

## setup/machine

| | |
|---|---|
| [`pc.sh`](setup/machine/pc.sh) | A laptop or workstation from nothing. **Start here.** |
| [`jetson.sh`](setup/machine/jetson.sh) | Jetson Xavier NX, on the vehicle. |
| [`dgx.sh`](setup/machine/dgx.sh) | DGX Spark: docker, GPU runtime, the NGC-based image; `--models` for the weights. |
| [`gateway_switcher.sh`](setup/machine/gateway_switcher.sh) | Starlink ↔ 4G failover as a service (was on the Raspberry Pi). |
| [`docker.sh`](setup/machine/docker.sh) | Docker Engine and the compose plugin. |
| [`nvidia.sh`](setup/machine/nvidia.sh) | Let containers see the GPU. |
| [`udev.sh`](setup/machine/udev.sh) | `/dev/ugv_mcu`, a name that survives a reboot. |
| [`starlink.sh`](setup/machine/starlink.sh) | Sign in to the Tailscale mesh. Once per machine — after that `tablet_teleop.sh` brings the mesh up itself. |

## setup/assets

| | |
|---|---|
| [`vendor_livox.sh`](setup/assets/vendor_livox.sh) | The MID-360 driver and its SDK. |
| [`vendor_fastlio.sh`](setup/assets/vendor_fastlio.sh) | FAST-LIO2. |
| [`convert_cad.sh`](setup/assets/convert_cad.sh) | STEP → the mesh the URDF draws. |
| [`map_download.sh`](setup/assets/map_download.sh) | Map tiles, for somewhere with no signal. |
| [`fetch_semantic_models.sh`](setup/assets/fetch_semantic_models.sh) | SAM 3.1 + the VLM, resumable, over a bad link. |

## run/module — one thing at a time

| | |
|---|---|
| [`fcu.sh`](run/module/fcu.sh) | The CUAV V6X: IMU + GNSS on the STM32's old topics. `--probe` needs no ROS. |
| [`vlm.sh`](run/module/vlm.sh) | The VLM server (vLLM + Cosmos-Reason2-8B, FP8), started and asked about a camera frame. |
| [`sam3.sh`](run/module/sam3.sh) | The VLM + SAM 3.1 live on the camera, in one OpenCV window. `--frame` (no display), `--sample`, or a photo. |
| [`imu.sh`](run/module/imu.sh) | *STM32 only.* The readings, and a 3-D attitude that turns with the sensor. |
| [`gps.sh`](run/module/gps.sh) | *STM32 only.* Coordinates on a map. `--raw` for the receiver's own sentences. |
| [`lidar.sh`](run/module/lidar.sh) | The MID-360, after checking the network — which is where it fails. |
| [`camera.sh`](run/module/camera.sh) | The cameras on ROS 2 + a window (raw, SAM 3.1 risk). `--list` first. |
| [`can.sh`](run/module/can.sh) | The chassis CAN bus. **Receive only.** |
| [`uros.sh`](run/module/uros.sh) | *STM32 only.* The micro-ROS agent alone. |
| [`model.sh`](run/module/model.sh) | The URDF in rviz. `--mesh` for the CAD, `--pick` to click a mount position and get its `<origin>` line. |

## run/system — several together

| | |
|---|---|
| [`fastlio2.sh`](run/system/fastlio2.sh) | LiDAR-inertial odometry. `--save-map` records the cloud. |
| [`ekf_gps_imu.sh`](run/system/ekf_gps_imu.sh) | GNSS and IMU fused, on a map. No LiDAR. |
| [`localization.sh`](run/system/localization.sh) | Odometry, plus where that odometry is on Earth. |
| [`voxel.sh`](run/system/voxel.sh) | The 3-D grid: LiDAR and cameras in ONE costmap layer. `--save-map` banks it. |
| [`navigation.sh`](run/system/navigation.sh) | Costmaps, planner, controller. |
| [`autonomy.sh`](run/system/autonomy.sh) | All eight nodes. Bring them up one at a time first. |
| [`semantic_terrain.sh`](run/system/semantic_terrain.sh) | FAST-LIO2 + V6X + camera + VLM/SAM 3.1 + the terrain costmap + the GCS bridge. |

## run/operate

| | |
|---|---|
| [`vehicle.sh`](run/operate/vehicle.sh) | *STM32 only.* Flash if needed, then the agent. |
| [`teleop.sh`](run/operate/teleop.sh) | *STM32 only.* Keyboard, or `--joy` for a gamepad. |
| [`tablet_teleop.sh`](run/operate/tablet_teleop.sh) | Cameras, model, bridge and console — for a phone or tablet. |
| [`gcs_bridge.sh`](run/operate/gcs_bridge.sh) | The Android GCS -> Teensy + V6X, as the Raspberry Pi did it — but it stops on silence. |

> Closing the teleop window **stops the vehicle**. The firmware brakes after
> 300 ms with no `/cmd_vel`, and a host that crashed and a window that was
> closed look identical from the board's side.

## run/inspect

| | |
|---|---|
| [`dashboard.sh`](run/inspect/dashboard.sh) | Everything, in a terminal. No X11, so it works over ssh. |
| [`diagnose.sh`](run/inspect/diagnose.sh) | **"Something is wrong and I do not know what."** Start here. |
| [`rviz.sh`](run/inspect/rviz.sh) | rviz2 with the vehicle's config, for watching a running stack. |
| [`map.sh`](run/inspect/map.sh) | A recording from `outputs/`. `--list` shows what there is. |

## run/sim

| | |
|---|---|
| [`forest.sh`](run/sim/forest.sh) | The vehicle in Gazebo: sloping terrain, trees, rocks, buildings, moving animals. Development machines only. |
