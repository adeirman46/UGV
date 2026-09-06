# Architecture

One vehicle, split at one line: **what must not fail, and what must be clever.**

---

## The split

```
┌─────────────────────────────────────────────────────────────────────────┐
│  LOW LEVEL — STM32G474RE, PlatformIO, no operating system               │
│                                                                         │
│  Owns: the two serial sensors, the on-board EKF, the e-stop, and the    │
│        command timeout.                                                 │
│  Property: it works, or the vehicle stops. There is no third outcome.   │
└────────────────────────────────┬────────────────────────────────────────┘
                                 │  micro-ROS · XRCE-DDS · 115200
                                 │  ONE USB cable: power, flash, data
┌────────────────────────────────┴────────────────────────────────────────┐
│  HIGH LEVEL — ROS 2, Linux, containers                                  │
│                                                                         │
│  Owns: LiDAR, cameras, mapping, planning, comms, the operator.          │
│  Property: it may crash, be rebuilt, or be swapped for different        │
│            hardware entirely — and the vehicle still stops safely.      │
└─────────────────────────────────────────────────────────────────────────┘
```

**The line is where "must not fail" ends.** Everything above it is allowed to
crash. That is not a hope, it is enforced: the firmware brakes to zero after
300 ms of silence on the command channel, so a host that segfaults, a USB cable
that falls out and a container being rebuilt are indistinguishable from below
and all three stop the vehicle.

### Why the sensors are below the line

Both the IMU and the GNSS are wired to the MCU, and they are fused there. The
reason is timestamps.

`dt` between IMU samples is measured **by the microcontroller that received the
bytes** — not inferred on a Linux host after a USB round trip and a scheduler
delay. A 25 Hz sample stream whose intervals are jittered by ±10 ms of host
scheduling is a stream whose derivative is wrong by 25%, and an EKF integrates
that derivative. The MCU has no scheduler to be delayed by.

The host is free to ignore the fused result entirely and run its own filter on
the raw `/ugv/imu/data` and `/ugv/gnss/fix` — and on the heavy profile it does exactly that.
Publishing both is what makes that choice available.

---

## Frames

REP-105, and the rule that matters most in the whole stack:

```
map ─────────────────► odom ─────────────────► base_link
       jumps                   NEVER jumps
       globally accurate       locally accurate, drifts slowly
```

| Edge | Meaning | Published by |
|---|---|---|
| `map → odom` | The global correction. **Allowed to jump.** | localization |
| `odom → base_link` | Continuous motion. **Must never teleport.** | localization |
| `base_link → imu_link` | Static | `ugv_description` |
| `base_link → gnss_link` | Static | `ugv_description` |
| `base_link → lidar_link` | Static | `ugv_description` |

> **Exactly one node may publish each edge.** Two publishers of one transform is
> a TF conflict, and it presents as a vehicle that vibrates in rviz and works for
> ten minutes before oscillating. It is very hard to attribute after the fact.

### Why the firmware publishes no TF

The board's fused solution is GNSS-anchored, so it is globally referenced and it
**steps** when a fix arrives. That makes it a `map`-frame quantity wearing `odom`
clothing.

So the bridge publishes it as a **message** (`/ugv/odom/fused`) for whoever wants
it, and as a **transform** only when `publish_tf:=true` — which exists for the
simplest possible bring-up, with nothing else running, and warns loudly when
enabled.

Once [stage 3](algorithms.md#6-build-it-in-this-order) is up, `robot_localization`
owns the tree and this stays off for good.

---

## Modules

Each is a directory with `include/<name>/`, `src/`, a `README.md`, and a stated
contract. A module is defined by **what it publishes**, not by what is inside it —
that is what makes the two compute profiles interchangeable.

### Low level — `ugv/src/low_level`

```
modules/                 shared, reusable, no main()
├── ugv_board/           the pinout. Every project includes it; none redefines it.
├── ugv_uros/            micro-ROS: the board IS a ROS 2 node.
├── ugv_imu_mra02/       MRA02 decoder + the gravity-removal transform
├── ugv_gnss_rtk/        DFRobot rover over UART, with its four silent traps handled
└── ugv_ekf/             6-state loosely-coupled GNSS/INS filter

projects/                one PlatformIO project each — separate builds, separate flashes
├── gnss_rtk/            the receiver alone
├── imu/                 the IMU alone
├── sensor_hub/          the flight firmware: both, fused, + commands + e-stop
└── diag_uart_probe/     "is anything on that wire, and at what baud?"

tests/                   host tests, CMake, no board required
```

**Why one project per sensor.** A project you can build in isolation is a project
you can *bring up* in isolation. When a position looks wrong in `sensor_hub` it
could be the receiver, the IMU, the mounting sign or the filter; when it looks
wrong in `gnss_rtk` there is exactly one suspect. That turns an afternoon of
bisection into two minutes.

**What they must not have separately** is the board, the toolchain or the pinout.
A pin number that appears in four `platformio.ini` files will eventually disagree
with itself, and the symptom is the standalone `imu` project working on the bench
while `sensor_hub` reads silence from the same physical module. Hence
`modules/ugv_board` and `projects/common.ini`.

### High level — `ugv/src/high_level`

```
ugv_msgs/                three messages. Everything else uses a standard type.
ugv_description/         URDF + the static transforms
sensing/
├── ugv_lidar/           Livox MID-360
└── ugv_camera/          4 × Arducam IMX900
localization/            odom→base_link and map→odom
perception/              detection, segmentation, BEV
mapping/                 ground segmentation → costmap / ESDF
planning/                Nav2
control/                 velocity → the bridge
safety/                  watchdogs, geofence, e-stop arbitration
comms/                   Starlink / 4G / RF link management
```

---

## The link

The firmware builds standard ROS 2 messages directly and micro-ROS carries them.
There is no header shared between two codebases because there is no second
codebase — no bridge node, no wire format, nothing to keep in step.

### One place defines the interface

The firmware IS the ROS 2 node. It builds `sensor_msgs/Imu`, `sensor_msgs/NavSatFix`
and `nav_msgs/Odometry` directly and micro-ROS puts them on the graph, so there is
no wire format to keep in step between two codebases and no bridge node to
maintain.

That removes a whole class of bug. The previous design had a text protocol with a
field order defined in one header and parsed in another; a field added on one
side and forgotten on the other broke it **silently** — the checksum still
passed, the sentence still parsed, and one number was quietly in the wrong
column. A `sensor_msgs/Imu` has no columns to get wrong.

It also means every ROS 2 tool works with no adapter: `ros2 topic echo`,
`ros2 bag record`, rviz, rqt, foxglove.

**The cost, stated plainly.** The board's data now requires the micro-ROS agent
to be running. `cat /dev/ttyACM0` shows binary XRCE-DDS frames, not something a
human reads, so bring-up goes through `./scripts/run/module/uros.sh` rather than through
a terminal. The bring-up firmwares (`imu`, `gnss_rtk`, `diag_uart_probe`) exist
for exactly that gap: they print plain lines for a human and need nothing at all.


### The version field

`/diagnostics` carries the firmware hash. A consumer **refuses to interpret** a build
it does not know, and says so at `FATAL` — because a changed field order means
every value after the first change is silently in the wrong column, and guessing
produces a position that is well-formed and wrong.

---

## Time

The board stamps every sample with its own uptime in milliseconds. That is the
honest clock — but it has an unknown offset from ROS time.

The naive fix, stamping everything with `now()` on arrival, throws away exactly
the precision the board went to the trouble of measuring and adds the host's
jitter on top.

So `ClockSync` estimates the offset with a running **minimum** of
`ros_now − mcu_uptime`. Minimum, not average: transport delay is one-sided — it
can only ever make a sample look *later* than it was, never earlier — so the
smallest observed difference is the sample that suffered least. An average is
biased by every slow sample. The minimum is re-established over a 30-second
sliding window so clock drift between the two oscillators is tracked rather than
latched at boot, and a board that resets is detected and re-seeded.

---

## Deployment

| | Development | Jetson Xavier NX | DGX Spark |
|---|---|---|---|
| OS | Ubuntu 22.04 | JetPack 5.1.x (L4T r35, Ubuntu 20.04) | DGX OS 7 (Ubuntu 24.04) |
| Arch | x86_64 | aarch64 | aarch64 |
| ROS 2 | Humble | **Humble** (from `dustynv/ros`) | **Jazzy** |
| Image | `ugv:dev` | `ugv:jetson` | `ugv:dgx` |
| Profile | `full` — rviz2, Nav2 | `base` — headless | `full` |

Ubuntu 20.04 has no Humble binaries, so the Jetson uses NVIDIA's Jetson-containers
build of Humble from source. Ubuntu 24.04's native distribution is Jazzy, so the
Spark uses that rather than paying the same from-source cost for nothing.

**Two distributions is a real cost.** It is affordable because the Jetson and the
Spark are *alternative* brains for one vehicle, never two halves of one — so
nothing has to interoperate over DDS between them, which is where cross-distro
normally becomes painful. It demands that our own code stay distro-agnostic, and
CI builds both so the day someone writes something Jazzy-only, the Jetson build
fails on the pull request rather than on the vehicle.

---

## Safety

Three rules, in [`command.cpp`](../ugv/src/low_level/projects/sensor_hub/src/command.cpp). Each exists because of a specific failure.

1. **No command, no motion.** Silence longer than 300 ms brakes to zero and
   latches `link-timeout`. Deliberately shorter than any human reaction time.
2. **E-stop does not self-clear.** Release takes an explicit message, and it
   releases the *latch* without arming the vehicle — motion resumes only when a
   fresh command arrives, so a release cannot resume the motion that was
   interrupted.
3. **A malformed command is not a command.** Acknowledged as rejected, and it
   does **not** refresh the timeout — otherwise a host emitting garbage at 50 Hz
   keeps the vehicle alive while commanding nothing coherent.

Plus a hard velocity ceiling in the firmware that **rejects** rather than clamps.
Clamping would let a wildly wrong command drive the vehicle at the limit while
reporting success. The vehicle's *configured* envelope is a separate, lower limit
in the ROS parameters, and that one clamps — the two limits do different jobs.

`estop_source` is carried in every status message because *"why did it stop?"* is
asked at the worst possible moment and must not require a debugger to answer.
