# What to actually run

You asked for a recommendation: something light for the Jetson, something
capable for the Spark. This is that recommendation, and — more usefully — the
order to build it in.

The short version: **two profiles, one interface.** Both satisfy the same handful
of ROS 2 topics and the same TF tree, so swapping a Jetson for a Spark is a
different launch file and nothing else. The heavy profile is not a rewrite of the
light one; it is the same skeleton with better organs.

---

## 1. What the two features actually demand

> 1. Real-time navigation (and mapping) using waypoints, with obstacle avoidance
> 2. Return to home

Stripped to their requirements, those are five things:

| Need | Why it is not optional |
|---|---|
| **A pose that never jumps** | A controller differentiates position. A 2 m GNSS step at 1 Hz reads as 2 m/s of phantom velocity, and the controller will act on it. |
| **A pose anchored to the world** | Waypoints are latitude and longitude. Odometry alone drifts away from them. |
| **A map of what is in the way** | Right now, at 10 Hz, in the vehicle's own frame. |
| **A path, and something that follows it** | Global route + local controller. These are separate jobs with separate failure modes. |
| **A trail to come back along** | Return-to-home is not "drive to the start". It is "retrace a path known to be drivable". |

The first two are one problem with two answers, and conflating them is the single
most common way a stack like this goes wrong — see §2.

---

## 2. The one thing to get right first: who owns the TF tree

REP-105 gives you two frames above `base_link`, and they mean different things:

```
map ──────────► odom ──────────► base_link
     jumps            never jumps
     globally         locally accurate,
     accurate         drifts slowly
```

* `odom → base_link` must be **continuous**. Something that never teleports.
* `map → odom` carries the **correction**, and is allowed to jump.

**Exactly one node may publish each edge.** Two publishers of one transform is a
TF conflict that presents as a vehicle vibrating in rviz, and it is why
the micro-ROS agent publishes `publish_tf: false` by default — the board's fused
solution is GNSS-anchored, so it is a `map`-frame quantity wearing `odom`
clothing. It is published as a *message* for whoever wants it, and as a transform
only during the simplest possible bring-up.

Getting this right on day one is what makes every later stage a drop-in.

---

## 3. The interface both profiles satisfy

Write this down once and neither profile can surprise the other.

| Topic | Type | Published by | Rate |
|---|---|---|---|
| `/ugv/imu/data` | `sensor_msgs/Imu` | the micro-ROS agent | 25 Hz |
| `/ugv/gnss/fix` | `sensor_msgs/NavSatFix` | the micro-ROS agent | 1 Hz |
| `/ugv/fused_fix` | `ugv_msgs/FusedFix` | the micro-ROS agent | 25 Hz |
| `/livox/lidar` | `sensor_msgs/PointCloud2` | lidar driver | 10 Hz |
| `/livox/imu` | `sensor_msgs/Imu` | lidar driver | 200 Hz |
| **`/odometry/filtered`** | `nav_msgs/Odometry` | **localization** | ≥ 20 Hz |
| **TF `odom→base_link`** | — | **localization** | ≥ 20 Hz |
| **TF `map→odom`** | — | **localization** | ≥ 1 Hz |
| **`/local_costmap/costmap`** | `nav_msgs/OccupancyGrid` | **mapping** | 5–10 Hz |
| `/cmd_vel` | `geometry_msgs/Twist` | planning | ≥ 20 Hz |

The bold rows are the contract. Everything above them is a sensor; everything
below consumes them. **Swap what fills the bold rows and nothing else changes.**

> **Use the LiDAR's own IMU for LiDAR odometry, not the MRA02.** The MID-360 has
> a built-in ICM40609 at 200 Hz, hardware-synchronised to the scan. LiDAR-inertial
> odometry needs microsecond alignment between the two, and the MRA02 — 25 Hz,
> across a UART, through a bridge — cannot give it. The MRA02's job is the
> vehicle-level fused fix and the heading through a GNSS dropout, which is a
> different job at a different timescale. Two IMUs is not redundancy here; it is
> two instruments for two measurements.

---

## 4. Profile: `edge` — Jetson Xavier NX

Target: **everything on CPU except one detector, and headroom to spare.** The
Xavier NX is 6 Carmel cores and 8 GB. Budget it like a machine that has to run
for eight hours in the sun, not like a benchmark.

### Localization

**FAST-LIO2** on the MID-360 + its internal IMU.

Why this one: it is tightly-coupled iterated-EKF LiDAR-inertial odometry, plain
C++, no GPU, and the MID-360's non-repetitive scan pattern is its home ground. On
an Xavier NX it runs 10 Hz mapping in well under one core. LIO-SAM needs loop
closure and GTSAM to shine; Point-LIO is better on aggressive motion you do not
have. FAST-LIO2 is the best ratio of "works out of the box" to "costs nothing".

Then **`robot_localization`** to anchor it:

```
FAST-LIO2  ──► odom → base_link         (continuous, 10–50 Hz)
                    │
navsat_transform ───┼──► map → odom     (correction, 1 Hz)
   ▲                │
/ugv/gnss/fix ──────┘
```

`navsat_transform_node` turns the RTK fix into a `map`-frame pose; an `ekf_node`
fuses that against the LIO odometry and publishes `map→odom`. Weight the fix by
the covariance the bridge already fills in from the GGA quality digit — an
RTK-fixed solution and a standalone one must not pull equally hard, and that is
handled for you as long as nobody overwrites the covariance with a constant.

**Cost:** ~1 core. **Output:** the three bold rows above.

### Mapping / costmap

**Nav2 costmap_2d** with:

1. **Ground segmentation first.** Run [Patchwork++](https://github.com/url-kaist/patchwork-plusplus) or a ring-based
   ground filter on the raw cloud. Without it, every slope and every tuft of
   grass is an obstacle and the vehicle refuses to move. This is the single
   highest-value 200 lines in the outdoor stack.
2. **`spatio_temporal_voxel_layer`** (STVL) on the segmented cloud. It is a
   sparse voxel grid with time-based decay, which is what you want outdoors:
   obstacles that were seen once and are gone stop blocking the path instead of
   haunting the costmap for ever.
3. **Inflation layer** tuned to the vehicle's turning radius, not its width.

Skip full 3D planning. On this hardware, a 2.5-D costmap with good ground
segmentation gets you 90% of the behaviour for 10% of the compute.

**Cost:** ~0.5 core.

### Planning and control

| Layer | Choice | Why |
|---|---|---|
| Global | **Smac Hybrid-A\*** (Ackermann) or **NavFn** (differential) | Hybrid-A\* respects a turning radius. Use NavFn only if the vehicle can turn in place. |
| Local | **Regulated Pure Pursuit → MPPI** | Start with RPP: a few hundred lines, almost free, and very hard to make behave badly. Move to Nav2's MPPI once the costmap is trustworthy — at ~1000 rollouts it holds 30–50 Hz on an Xavier and handles dynamic obstacles far better. |

Do not start with MPPI. A predictive controller on top of an untrustworthy
costmap produces confident, smooth, wrong behaviour, and you will spend the time
debugging the controller instead of the map.

**Cost:** ~1 core (RPP: ~0.2).

### Cameras

4× Arducam IMX900 is a lot of pixels for this machine. Be selective:

* **Front camera only on the critical path.** YOLO11n or YOLOv8n, INT8, compiled
  for the **DLA** — the Xavier NX has two, and a detector there costs
  approximately zero GPU and zero CPU. 15 Hz on one camera is plenty for
  "is that a person".
* The other three: record, and stream on demand for teleop. They are for the
  operator and for the bag file, not for the controller.

**Cost:** ~0.3 core + 1 DLA.

### Return to home

Nav2 behaviour tree over a **breadcrumb trail**: record the outbound pose every
N metres, then `NavigateThroughPoses` along the reversed list. Retracing a path
known to be drivable is dramatically more robust than replanning a fresh route
home through terrain you have never seen — which is what a naive "go to start"
does.

Add a fallback branch for GNSS loss: on `filter_state == DEGRADED`, keep going on
LIO alone and stop replanning global goals until the fix returns.

### Total

Roughly **3 of 6 cores** with RPP, ~4 with MPPI. Run the NX in its 6-core 15 W
mode and leave the rest for the OS, the drivers and the day you need it.

---

## 5. Profile: `heavy` — DGX Spark

Same skeleton. Better organs. Every one of these fills a bold row above.

### Localization → **FAST-LIVO2**

LiDAR-**inertial-visual** odometry. It adds the camera to the LIO problem, which
matters exactly where LiDAR-only degenerates: long corridors, open fields, and
tunnels — geometry with nothing to lock onto along one axis. You already have
`fastlivo2_gnss_denied` in `Combat-UGV`; this is where it belongs.

Keep `robot_localization` on top for the GNSS anchor. The bold rows do not change.

### Mapping → **nvblox**

GPU TSDF → ESDF at 30 Hz, with a Nav2 costmap plugin. This is the reason to have
a Spark. An ESDF is a distance field, not an occupancy grid: the planner gets
"how far is the nearest obstacle, in 3D" as a continuous quantity, which is
exactly what a gradient-based planner wants and what a 2-D costmap cannot give.
Overhanging branches, low bars and drop-offs all become representable.

> Confirm nvblox's arm64 / CUDA 13 support against your DGX OS image before
> committing to it. It is the right architecture; the packaging on brand-new
> Blackwell arm64 is the part to verify early rather than discover late.

### Perception → multi-camera BEV

Now the four cameras earn their place:

* **Per-camera semantic segmentation** (SegFormer-B2, or DDRNet-23 for speed),
  projected into a shared bird's-eye grid and fused with the LiDAR occupancy.
  This is what separates *traversable* from *occupied* — mud, water and tall
  grass are all "free" to a LiDAR and all bad to drive into.
* **Open-vocabulary detection** (YOLO-World, or Grounding DINO if latency
  allows) so "avoid people and animals" does not require retraining a detector
  every time the class list changes.
* Full **BEVFusion** if you want one network end to end — more capable, and a
  much larger training and maintenance commitment. Start with the two above.

### Planning → **GPU MPPI over the ESDF**

10 000+ rollouts against a 3-D distance field, at 50 Hz. The same MPPI, given a
better map and more samples, plans through gaps the 2-D profile has to go around.

### What the heavy profile buys, honestly

Better degenerate-geometry robustness, real 3-D obstacle avoidance, and semantic
traversability. It does **not** buy better waypoint following in an open field —
the edge profile already does that well. Choose it for terrain and clutter, not
for the spec sheet.

---

## 6. Build it in this order

Each stage is independently demonstrable, and each one de-risks the next. Do not
skip ahead; every stage you skip becomes a suspect when the next one misbehaves.

| Stage | Goal | Done when |
|---|---|---|
| **0** ✅ | The link | `ros2 topic hz /ugv/imu/data` reads 25. **This exists.** |
| **1** | Teleop | A gamepad drives the vehicle. The e-stop stops it. Nothing autonomous yet. |
| **2** | LiDAR odometry | FAST-LIO2 publishes `odom→base_link`. Drive a loop; the map does not smear. **No GNSS yet** — one problem at a time. |
| **3** | Global anchor | `robot_localization` publishes `map→odom`. The vehicle's dot sits on the right building in rviz. |
| **4** | Costmap | Ground segmentation + STVL. Walk in front of it; the costmap fills in. Still no planner. |
| **5** | Waypoints | Nav2 + RPP drives to a goal in **open space**. No obstacles yet. |
| **6** | Avoidance | Put a box in the path. It goes around. |
| **7** | Return to home | Breadcrumb trail + reversed `NavigateThroughPoses`. |
| **8** | Cameras | Detection on the front camera feeds the costmap. |
| **9** | Heavy profile | Swap in FAST-LIVO2 + nvblox on the Spark. The bold rows are unchanged, so stages 5–8 keep working. |

**Stage 2 is the one people rush and regret.** If the LiDAR odometry smears, every
stage after it is built on a lie, and the symptom appears at stage 6 as "the
obstacle avoidance is bad".

---

## 7. Where OpenStreetMap fits

`Vision_Pilot_CAN_Open` already has `osm_map`, `router` and `tile_source`. They
are worth porting, and they belong at the **route** layer, above Nav2:

```
OSM router  ──► a list of waypoints along real roads  ──► Nav2 (per waypoint)
                                                          └─► local avoidance
```

OSM answers "which roads get me from here to there". Nav2 answers "how do I get
to the next waypoint without hitting anything". Neither can do the other's job:
OSM does not know about the fallen branch, and Nav2 does not know the road exists
100 m away.

That split also gives return-to-home a second implementation for free — route
home over OSM when the breadcrumb trail is unusable.

---

## 8. Four things not to do

1. **Do not let two nodes publish `map→odom`.** SLAM and `navsat_transform` will
   both offer. Pick one. The symptom of getting this wrong is a vehicle that
   works for ten minutes and then oscillates, and it is very hard to attribute.

2. **Do not start with a learned end-to-end policy.** Not because it cannot work,
   but because when it misbehaves there is nothing to inspect. Get the classical
   stack to stage 7, then replace individual pieces — a learned local planner
   inside a working BT is debuggable; a learned everything is not.

3. **Do not run 3-D planning on the Xavier.** It fits, and it leaves no headroom
   for the day something needs it.

4. **Do not fuse the MRA02 into the LiDAR odometry.** It is the wrong instrument
   at the wrong rate through the wrong path. Use the MID-360's own IMU. See §3.

---

## 9. Packages, concretely

| Row of the contract | `edge` (Jetson) | `heavy` (Spark) |
|---|---|---|
| `odom→base_link` | FAST-LIO2 | FAST-LIVO2 |
| `map→odom` | `robot_localization` + `navsat_transform` | same |
| ground removal | Patchwork++ | Patchwork++ (or learned) |
| costmap | Nav2 + STVL | nvblox ESDF + Nav2 plugin |
| global planner | Smac Hybrid-A\* | Smac Hybrid-A\* over ESDF |
| local controller | RPP → Nav2 MPPI | GPU MPPI |
| camera | YOLO11n INT8 on DLA | segmentation → BEV + open-vocab detection |
| behaviour | Nav2 BT + breadcrumb RTH | same |

Every one of those is open source, ROS 2 native, and has been run on this class
of hardware by someone else first. That is deliberate: the novel part of this
vehicle should be the vehicle, not the SLAM.
