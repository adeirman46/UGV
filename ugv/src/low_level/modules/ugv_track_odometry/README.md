# ugv_track_odometry

Differential-drive odometry for the tracked chassis: two motors, one per
sprocket. Motor rpm in, pose out.

Full derivation and the calibration procedure:
[docs/odometry.md](../../../../../docs/odometry.md).

## Use it

```cpp
#include "ugv_track_odometry/track_odometry.hpp"
using namespace ugv::odom;

Drivetrain d;                    // 298 mm sprocket, 15:1 — this vehicle's
Chassis    c;
c.track_gauge_m = 0.60;          // MEASURE THIS on the machine

TrackOdometry odom(d, c);

// From CAN, per side. The rpm is unsigned; the gear carries the direction.
const double vl = d.track_speed_from_motor_rpm(signed_rpm(left.motor_speed_rpm,  left.gear));
const double vr = d.track_speed_from_motor_rpm(signed_rpm(right.motor_speed_rpm, right.gear));

odom.update(vl, vr, gyro_wz, /*have_gyro=*/true, dt);
// odom.x(), odom.y(), odom.yaw(), odom.slip_rate()
```

## The arithmetic

```
v_track = π · D_pitch · n_motor / (60 · gear_ratio)      = 0.0010402 · n_motor

v_x = (v_R + v_L) / 2 · slip
ω_z = (v_R − v_L) / B
```

Standard differential drive. Two sprockets driven independently: the mean is
forward speed, the difference across the gauge is turn rate.

| | this vehicle |
|---|---|
| sprocket pitch diameter | **0.298 m** |
| gear ratio | **15:1** |
| π·D | 0.93619 m per sprocket revolution |
| 3000 motor rpm | 3.12 m/s (11.2 km/h) |

## Three numbers that are not on a drawing

| | default | how to get it |
|---|---|---|
| `track_gauge_m` | 0.60 *(placeholder)* | a tape measure, centre to centre |
| `longitudinal_slip` | 1.0 | drive a measured 20 m |
| `icr_factor` | **1.0** = plain differential drive | optional; only if the slip signal says so |

## Take yaw from the gyro

`v_x` from the tracks, `ω_z` from the IMU. Not a compromise — a MEMS gyro
measures yaw rate directly, to a fraction of a degree per second, with no
dependence on what is under the tracks. The IMU is already there and needs no
calibration that expires when the surface changes.

### The disagreement is worth more than the yaw

The track-derived `ω_z` is still computed and compared against the gyro. The
difference is the **slip** estimate:

```cpp
odom.slip_rate()    // rad/s of disagreement, low-passed
odom.slip_ratio()   // normalised by turn rate — comparable across speeds
```

Near zero, the tracks are gripping and `v_x` can be believed. Large, and they are
spinning — so `v_x` is over-reading too and the odometry should be weighted down.
It is the only on-board signal that says so.

## What it is for

```
odom → base_link    this module. Smooth, continuous, DRIFTS. Never jumps.
map  → odom         GNSS / LiDAR. Jumps, and that is its job.
```

Not a position estimate — the smooth short-term motion a controller
differentiates. Bounding its drift is
[stage 3](../../../../../docs/algorithms.md)'s problem.

## Two ways it is silently wrong, both tested

**A dropout is a gap, not a long timestep.** Integrating half a second of the
newest velocity after a lost CAN frame teleports the pose, which is exactly what
REP-105 forbids. Steps with `dt > 0.2 s` are refused.

**Euler integration cuts every corner.** The error accumulates in one direction,
so a loop never closes. This uses midpoint (RK2): advance heading by half the
step, move along *that* heading, then finish the turn.

```bash
./scripts/ugv.sh test        # 19 cases, no board required
```
