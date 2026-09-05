# high_level — ROS 2

One colcon workspace, organised by what each package is *for*.

```
ugv_msgs/                three messages. Everything else uses a standard type.
sensing/
├── (none — the board speaks micro-ROS; the agent bridges it)
├── ugv_lidar/           Livox MID-360 + a health node
└── ugv_camera/          4 × Arducam IMX900 + a health node
perception/
localization/            odom→base_link and map→odom            (stage 3)
mapping/                 ground segmentation → costmap / ESDF   (stage 4)
planning/                Nav2                                    (stage 5)
control/  safety/  comms/
```

Stages refer to [docs/algorithms.md](../../../docs/algorithms.md), which is the
plan for the empty directories.

## Standard types wherever one exists

A custom message is a decision to be incompatible with rviz, Nav2,
`robot_localization`, `rosbag2` and every tool written against ROS 2. It is made
only where the standard says nothing — here, exactly three times:

| | Why no standard type fits |
|---|---|
| `McuStatus` | Firmware health has no ROS equivalent. |
| `FusedFix` | `NavSatFix` has no heading, speed, or filter-reported σ; `Odometry` has no geodetic position. This has all four. |
| `VehicleCommand` | What was *actually sent down the wire*, after limiting and mode arbitration. |

## Three health nodes, and why

the micro-ROS agent, `ugv_lidar` and `ugv_camera` each publish diagnostics, because
each of those devices fails in a way that **still looks like working**:

* A **LiDAR** publishes an empty cloud, or a tenth of the points, or timestamps
  minutes from the host's — and the driver reports success and rviz shows
  *something*.
* A **camera** publishes the same frame for ever. The topic keeps its rate, rviz
  keeps showing an image, and a detector sees a stationary world and reports it
  confidently. This is the one that costs a day.
* The **board** goes GNSS-only when the IMU stops decoding. The position is still
  correct; it just steps once a second and has no heading at a standstill.

None of those raises an error anywhere. All of them are one line in
`ros2 topic echo /diagnostics`.

## The bridge compiles the firmware's decoder

`ugv_uros/CMakeLists.txt` reaches into
`src/low_level/modules/ugv_link` and compiles `ugv_link.cpp` — the same file the
firmware compiles. Not copied. If the path is missing the package **refuses to
build** rather than falling back to a second implementation.

That is the whole design of the link: a field added on one side and forgotten on
the other is the most common way it breaks, and it breaks silently.

## Build

```bash
./scripts/ugv.sh build                    # everything
./scripts/ugv.sh build ugv_msgs     # one package and its dependencies
./scripts/ugv.sh test                     # host tests + package tests
```

The workspace root is `ugv/`, so `colcon` finds `ugv/src`. The firmware tree
carries a `COLCON_IGNORE` — it is a PlatformIO project, not a ROS package.
