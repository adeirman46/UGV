# high_level — ROS 2

One colcon workspace, organised by the plan's stages
([`UGV_VLM_Navigation_Plan.pdf`](../../../docs/semantic_navigation.md)).

```
ugv_msgs/                the VLM's terrain table. Everything else uses a standard type.
description/
└── ugv_description/     the URDF: hull, tracks, the rear hoop and its sensors
sensing/
├── ugv_fcu/             CUAV V6X over MAVLink: IMU + GNSS, QGC relay
├── ugv_lidar/           Livox MID-360 (vendor/: Livox-SDK2, livox_ros_driver2)
└── ugv_camera/          IMX900 capture, calibration -> camera_info
localization/            A  FAST-LIO2 (vendor/) + robot_localization (GPS)
perception/
└── ugv_semantics/       B+C  Cosmos-Reason2 VLM -> SAM 3.1 -> per-pixel risk
mapping/
└── ugv_terrain/         D  elevation_mapping_cupy (vendor/) + the risk layer
                            -> /ugv/terrain/costmap
navigation/
└── ugv_navigation/      E  Nav2: Smac Hybrid-A* + MPPI on that costmap
control/
├── ugv_gcs_bridge/      the Android GCS -> Teensy (UDP) + V6X
└── ugv_can_driver/      the chassis CAN bus, receive only
bringup/                 the launch files that start several stages at once
simulation/              Gazebo: the same URDF, the same topics
```

Vendored source (`*/vendor/`) is cloned at a pin by
`scripts/setup/assets/vendor_*.sh`, never committed: the `.repos` file next to
it says which commit, and why that branch.

## Health

`ugv_lidar` and `ugv_camera` each publish diagnostics, because each fails in a
way that **still looks like working**:

* A **LiDAR** publishes an empty cloud, or a tenth of the points, or timestamps
  minutes from the host's — and the driver reports success and rviz shows
  *something*.
* A **camera** publishes the same frame for ever. The topic keeps its rate, rviz
  keeps showing an image, and a detector sees a stationary world and reports it
  confidently. This is the one that costs a day.

Neither raises an error anywhere. Both are one line in
`ros2 topic echo /diagnostics`.

## Build

```bash
./scripts/ugv.sh build                    # everything
./scripts/ugv.sh build ugv_terrain        # one package and its dependencies
./scripts/ugv.sh test                     # the geometry check + package tests
```

The workspace root is `ugv/`, so `colcon` finds `ugv/src`.
