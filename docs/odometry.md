# Odometry and state estimation, for a tracked vehicle

Your UGV is **differential drive**: two motors, one driving the left sprocket and
one the right — the same model as a wheeled differential robot, with tracks
instead of wheels.

This page is how to compute it, and how to calibrate the numbers that cannot be
looked up.

---

## The chain

```
CAN 0x18F560EF ──► motor rpm ──► sprocket rpm ──► track speed ──► body velocity ──► pose
   50 Hz            (÷ 15)        (× π D)        (L and R)      (+ gyro)
```

Two links, and only the first is exact geometry.

### 1. Motor rpm → track speed  *(exact)*

```
v_track = π · D_pitch · n_motor / (60 · gear_ratio)
```

| | your vehicle |
|---|---|
| `D_pitch` | **0.298 m** — the sprocket's pitch circle |
| `gear_ratio` | **15:1** |
| π · D | 0.93619 m per sprocket revolution |

which collapses to

```
v_track [m/s] = 0.0010402 · n_motor [rpm]
```

| motor rpm | sprocket rpm | m/s | km/h |
|---:|---:|---:|---:|
| 600 | 40 | 0.62 | 2.2 |
| 1500 | 100 | 1.56 | 5.6 |
| 3000 | 200 | 3.12 | 11.2 |
| 4000 | 267 | 4.16 | 15.0 |

> **Use 298, not 340.** The drawing gives both. 340 mm is over the tooth *tips*;
> the track pins ride the pitch circle. Using the tip diameter over-reads every
> distance by 14% — 140 m on a 1 km mission, with nothing reporting a fault.

> **The 15:1 matters more than it looks.** At 1:1 the same 3000 rpm implies
> 168 km/h. That absurdity is the cheapest sanity check you have; if a distance
> is ever off by an integer-ish factor, this is the first thing to re-check.

### 2. Track speeds → body velocity  *(differential drive)*

```
v_x = (v_R + v_L) / 2  ·  slip
ω_z = (v_R − v_L) / B                    B = track gauge, centre to centre
```

Standard differential drive. Both sprockets are driven independently, so the
mean is forward speed and the difference across the gauge is turn rate. This is
what the module computes by default.

**Measure `B` once, with a tape** — centre of the left track to centre of the
right. It is the only geometric number here that is not on a drawing.

#### One optional correction

A track differs from a wheel in one respect: it cannot pivot. To rotate the hull
it has to slide sideways along its whole contact length, so a real tracked
vehicle turns slightly *slower* than the equation predicts. If you want to model
that:

```
ω_z = (v_R − v_L) / (2 · y_ICR)          y_ICR = icr_factor · B/2
```

`icr_factor` **defaults to 1.0** — plain differential drive, correction off.
Raise it only after driving the circle below and getting a number, because the
right value depends on the surface (grass and concrete differ).

---

## Take yaw from the gyro

`y_ICR` is a property of **the ground**, not of the vehicle. Tarmac and wet grass
give different values, and nothing on board can tell it which one it is on. No
calibrated value stays right.

So:

| | from | why |
|---|---|---|
| **v_x** | the tracks | direct, and slip is small on firm ground |
| **ω_z** | the **IMU gyro** | measures yaw rate directly, independent of the surface |

Differential drive gives a perfectly good `ω_z` on firm ground. The gyro is
better everywhere else, costs nothing extra — the IMU is already there — and
needs no calibration that expires when the surface changes.

This is not a compromise — it is the correct division of labour, and it is why
the IMU sits below the "must not fail" line with the motors.

### The disagreement is worth more than the yaw

The track-derived `ω_z` is still computed, and compared with the gyro. The
difference is published as **slip**:

```cpp
o.slip_rate()    // rad/s of disagreement, low-passed
o.slip_ratio()   // as a fraction of the turn rate — comparable across speeds
```

Near zero, the tracks are gripping and `v_x` can be believed. Large, and the
tracks are spinning — which means `v_x` is over-reading too, and the odometry
should be weighted **down** in the filter. It is the only on-board signal that
says so.

---

## Calibration

Three numbers, in this order. Each test isolates one — a single straight-line
test cannot separate a wrong gear ratio from longitudinal slip, because both
scale distance identically.

### 1. `gear_ratio` — cross-check against the controller

Drive at a steady speed. Compare, from `/diagnostics` and one CAN frame:

```
computed = 0.0010402 · motor_rpm · 3.6      [km/h]
reported = vehicle_speed_kph                (CAN 0x18F560EF, byte 7)
```

They should agree within ~1 km/h — the controller's own field is 1 kph per bit,
so it is too coarse for odometry but exactly right for catching a wrong ratio.
A factor-of-N disagreement is the ratio.

### 2. `longitudinal_slip` — a measured straight line

Mark 20 m on the surface you actually operate on. Drive it straight, note the
distance the odometry reports.

```
longitudinal_slip = 20.0 / reported_distance
```

Expect 0.95–1.00 on firm ground. Repeat on grass; if it differs a lot, that is
your answer about how much to trust odometry off-road.

### 3. `icr_factor` — optional, and only if the tracks need it

Leave it at 1.0 to start. Then drive a slow, steady circle and watch
`slip_rate()` — that number is the tracks-versus-gyro disagreement, so if plain
differential drive already describes your vehicle it will sit near zero and there
is nothing to correct.

If it does not, raise `icr_factor` until `slip_rate()` is **minimised**. Tuning it
to zero is exactly tuning the model to the vehicle.

```bash
./scripts/run/inspect/dashboard.sh     # watch it while you drive the circle
```

Do it on the surface you care about, and do not expect the value to hold on a
different one.

---

## Where this sits in the stack

```
odom → base_link     this module. Smooth, continuous, DRIFTS. Never jumps.
map  → odom          GNSS / LiDAR. Jumps, and that is its job.
```

Track odometry is **not** a position estimate. It is the smooth, continuous
short-term motion that a controller differentiates and that bounds a scan match
between corrections. It drifts, and bounding that drift is
[stage 3](algorithms.md#6-build-it-in-this-order)'s problem, not this module's.

Exactly one node may publish each edge — see
[architecture.md](architecture.md).

---

## Reading it from CAN

Everything above starts from one message:

| | |
|---|---|
| `0x18F560EF` | PGN `0x0F560`, 50 ms. Bytes 3–4 motor rpm, byte 1 gear, byte 7 road speed |

The rpm is **unsigned** — direction lives in the gear bits. A vehicle in neutral
being pushed still reports rpm, so `signed_rpm(rpm, gear)` applies the sign
where no caller can forget it.

> **Two motors, one documented controller.** The vendor protocol describes a
> single MCU at 0xEF; your vehicle has left and right drives. Either they use
> different source addresses or only an aggregate is published — a question for
> the live bus, not the document. The decoder accepts the message from **any**
> source address and keeps the results apart by it, so both cases work unchanged.

See [`ugv_can`](../ugv/src/low_level/modules/ugv_can/) and
[docs/reference/](reference/).
