# Interfaces

The contract each module publishes and consumes. **A module is defined by this
page, not by what is inside it** — which is what makes the two compute profiles
in [algorithms.md](algorithms.md) interchangeable.

---

## Topics

### Published by the STM32 itself, over micro-ROS — working today

| Topic | Type | Rate | QoS |
|---|---|---|---|
| `/ugv/imu/data` | `sensor_msgs/Imu` | 25 Hz | sensor data |
| `/ugv/gnss/fix` | `sensor_msgs/NavSatFix` | 1 Hz | sensor data |
| `/ugv/odom/fused` | `nav_msgs/Odometry` | 25 Hz | sensor data |
| `/ugv/fused_fix` | `ugv_msgs/FusedFix` | 25 Hz | sensor data |
| `/ugv/mcu_status` | `ugv_msgs/McuStatus` | 1 Hz | reliable |
| `/ugv/command_echo` | `ugv_msgs/VehicleCommand` | 20 Hz | reliable |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz | reliable |

### Consumed by `sensor_hub` (the firmware)

| Topic | Type | Notes |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Clamped to the configured envelope, then sent at 20 Hz **including zeros** — the firmware brakes on silence, so a heartbeat is the only thing separating "nothing to say" from "the host has died". |
| `/ugv/estop` | `std_msgs/Bool` | **Transient-local**, so a node that starts *after* the stop was asserted still learns about it. An e-stop that exists only in the moment it was published is one a restarting node silently clears. |

### The contract the autonomy stack must satisfy

These are the rows that matter. Fill them with anything; nothing downstream cares.

| Topic / transform | Type | Min rate | Filled by |
|---|---|---|---|
| **TF `odom → base_link`** | — | 20 Hz | localization |
| **TF `map → odom`** | — | 1 Hz | localization |
| **`/odometry/filtered`** | `nav_msgs/Odometry` | 20 Hz | localization |
| **`/local_costmap/costmap`** | `nav_msgs/OccupancyGrid` | 5 Hz | mapping |
| **`/cmd_vel`** | `geometry_msgs/Twist` | 20 Hz | planning |

`edge` fills them with FAST-LIO2 + `robot_localization` + STVL + Nav2.
`heavy` fills them with FAST-LIVO2 + `robot_localization` + nvblox + GPU MPPI.
**Same rows.** That is the entire portability story.

---

## Why so few custom messages

Three. Everything else uses a standard type.

A custom message is a decision to be **incompatible** with rviz, Nav2,
`robot_localization`, `rosbag2` and every tool written against ROS 2. It is worth
making only where the standard says nothing:

| Message | Why no standard type fits |
|---|---|
| `ugv_msgs/McuStatus` | Firmware health has no ROS equivalent. `/diagnostics` carries a *summary* of it; this carries the fields. |
| `ugv_msgs/FusedFix` | `NavSatFix` has no heading, no speed, and no filter-reported σ. `Odometry` has no geodetic position. This has all four. |
| `ugv_msgs/VehicleCommand` | Records *what was actually sent down the wire* after limiting and mode arbitration. |

> `/ugv/command_echo` exists for one reason: **"the planner commanded X" and "the
> vehicle was commanded X" are different claims.** After an incident, the
> difference between them is the whole investigation. It costs one message a
> cycle and it is recorded by default.

---

## Frames

| Frame | Meaning |
|---|---|
| `map` | Global, GNSS-anchored. Jumps. |
| `odom` | Locally continuous. Drifts. **Never jumps.** |
| `base_link` | Vehicle origin. x forward, y left, z up. |
| `imu_link`, `gnss_link`, `lidar_link`, `cam_*_link` | Sensors, static from `base_link` |

**One publisher per transform.** See [architecture.md](architecture.md#frames).

---

## Units

REP-103 throughout: metres, seconds, radians, right-handed, x forward / y left /
z up.

**One deliberate exception**, and it is worth knowing about because the two signs
disagree:

| Quantity | Convention | Where |
|---|---|---|
| `heading_deg` | degrees **clockwise from true north** | the EKF, internally |
| yaw | radians **counter-clockwise from east** | `Odometry`, TF |
| `angular_rps` / `angular.z` | **+ is LEFT** (REP-103) | `geometry_msgs/Twist` |

Heading follows the map/compass convention because that is what a map, a compass
and an operator all mean by it. It is converted to a REP-103 yaw in exactly one
function, `heading_deg_to_yaw_rad()` in the bridge, and never again.

---

## Covariances

Filled from real numbers, never left at zero. A zero covariance is a claim of
perfect certainty, and it is the default — so anything that does not set one is
lying by omission.

| Field | Source |
|---|---|
| `NavSatFix.position_covariance` | σ² from the GGA quality class: RTK-fixed 2 cm, float 50 cm, DGPS 1 m, standalone HDOP × 2.5 m |
| `Odometry.pose.covariance[0,7]` | σ² from the **filter's own** estimate — it grows while the receiver is out |
| `Odometry.pose.covariance[35]` | yaw: 0.02 above 2 m/s, **1.0 below**. Heading is only observable from GNSS course, so it is worthless at a standstill — inflated rather than withheld, so a consumer that weights by covariance does the right thing with no special case for "stopped". |
| `Odometry.pose.covariance[14,21,28]` | z, roll, pitch: `1e6`. **Not estimated** — the board's filter is two-dimensional. |
| `Imu.orientation_covariance[0]` | `-1` when the module sent no quaternion. REP-145: that means "no orientation here". A zero quaternion with zero covariance would claim the vehicle is perfectly level and perfectly certain of it. |

---

## The link

The firmware builds standard ROS 2 messages directly. There is no wire format
between the board and the graph — micro-ROS carries `sensor_msgs/Imu` as
`sensor_msgs/Imu`, and the agent puts it on DDS.

```
STM32  ──micro-ROS (XRCE-DDS over USB)──►  agent  ──DDS──►  the graph
```

**MCU → graph**

| Topic | Type | Rate | QoS |
|---|---|---|---|
| `/ugv/imu/data` | `sensor_msgs/Imu` | 25 Hz | best-effort |
| `/ugv/gnss/fix` | `sensor_msgs/NavSatFix` | 1 Hz | best-effort |
| `/ugv/odom/fused` | `nav_msgs/Odometry` | 25 Hz | best-effort |
| `/ugv/events` | `std_msgs/String` | as they happen | reliable |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz | reliable |

**graph → MCU**

| Topic | Type | Rate |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | ≥ 10 Hz (**required** — 300 ms timeout) |
| `/ugv/estop` | `std_msgs/Bool` | on demand |
| `/ugv/reset_odometry` | `std_srvs/Trigger` (service) | on demand |

### QoS is part of the contract

The sensor topics are **best-effort** and the command topics are **reliable**,
and that is not a detail: a reliable subscriber and a best-effort publisher
**never connect** in ROS 2, and nothing reports an error. A topic that
`ros2 topic list` shows and `ros2 topic echo` never prints is almost always this.

```bash
ros2 topic echo /ugv/imu/data --qos-reliability best_effort
```

### Three rules the command path enforces


## Adding a module

1. **Write the contract here first** — which rows above it fills, and at what rate.
2. Create the package under the matching domain directory in
   `ugv/src/high_level/`.
3. Use standard message types unless this page justifies otherwise.
4. Add a `README.md` stating the contract and the parameters.
5. Add a `run_<name>.sh` to [`scripts/run/`](../scripts/run/).

Step 1 is not ceremony. A module whose contract is written down can be replaced
by a better one in an afternoon; a module whose contract is implicit in its code
can only be replaced by reading all of it.
