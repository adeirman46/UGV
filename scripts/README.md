# scripts

Two trees. `setup/` is what you run once per machine; `run/` is what you run
every day.

```
setup/
├── machine/    once per computer      pc jetson dgx docker nvidia udev starlink
└── assets/     things to fetch/build  vendor_livox vendor_fastlio fetch_models
                                       convert_cad map_download
run/
├── module/     ONE subsystem, alone   imu gps lidar camera_segmentation can uros model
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
| [`dgx.sh`](setup/machine/dgx.sh) | DGX Spark. |
| [`docker.sh`](setup/machine/docker.sh) | Docker Engine and the compose plugin. |
| [`nvidia.sh`](setup/machine/nvidia.sh) | Let containers see the GPU. |
| [`udev.sh`](setup/machine/udev.sh) | `/dev/ugv_mcu`, a name that survives a reboot. |
| [`starlink.sh`](setup/machine/starlink.sh) | Sign in to the Tailscale mesh. Once per machine — after that `tablet_teleop.sh` brings the mesh up itself. |

## setup/assets

| | |
|---|---|
| [`vendor_livox.sh`](setup/assets/vendor_livox.sh) | The MID-360 driver and its SDK. |
| [`vendor_fastlio.sh`](setup/assets/vendor_fastlio.sh) | FAST-LIO2. |
| [`fetch_models.sh`](setup/assets/fetch_models.sh) | SegFormer-B0 → ONNX. |
| [`convert_cad.sh`](setup/assets/convert_cad.sh) | STEP → the mesh the URDF draws. |
| [`map_download.sh`](setup/assets/map_download.sh) | Map tiles, for somewhere with no signal. |

## run/module — one thing at a time

| | |
|---|---|
| [`imu.sh`](run/module/imu.sh) | The readings, and a 3-D attitude that turns with the sensor. |
| [`gps.sh`](run/module/gps.sh) | Coordinates on a map. `--raw` for the receiver's own sentences. |
| [`lidar.sh`](run/module/lidar.sh) | The MID-360, after checking the network — which is where it fails. |
| [`camera_segmentation.sh`](run/module/camera_segmentation.sh) | Any camera: raw, segmentation, drivable. `--list` first. |
| [`can.sh`](run/module/can.sh) | The chassis CAN bus. **Receive only.** |
| [`uros.sh`](run/module/uros.sh) | The micro-ROS agent alone. You should not need it — the sensor scripts start it. |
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

## run/operate

| | |
|---|---|
| [`vehicle.sh`](run/operate/vehicle.sh) | Flash if needed, then the agent. |
| [`teleop.sh`](run/operate/teleop.sh) | Keyboard, or `--joy` for a gamepad. |
| [`tablet_teleop.sh`](run/operate/tablet_teleop.sh) | Cameras, model, bridge and console — for a phone or tablet. |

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
