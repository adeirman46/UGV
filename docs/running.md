# How to run it — the previous (STM32) low level

> **For the current vehicle — CUAV V6X, Teensy, DGX Spark — see
> [howto.md](howto.md).** This page is the STM32 Nucleo workflow: the micro-ROS
> agent, `imu.sh`, `gps.sh`, `vehicle.sh`, `teleop.sh`. Those scripts need the
> Nucleo plugged in and do nothing on the vehicle as it is now; what replaced
> each is in [howto.md](howto.md#retired-with-the-stm32).

Two ways to look at this vehicle, and they answer different questions.

Everything starts with the agent. The board is a ROS 2 node and the agent is what
puts it on the graph:

```bash
./scripts/run/module/uros.sh
```

| | | Needs |
|---|---|---|
| **Terminal dashboard** | *"What is the vehicle doing?"* | the agent |
| **IMU window** | *"Is the attitude right?"* | the agent, and a screen |
| **Map window** | *"Where is it, on a real map?"* | the agent, and a screen |
| **rviz2** | *"What can it see?"* | the agent, and a screen |

All four subscribe to the same topics. None of them talks to a serial port.

---

## 1. The dashboard — start here

```bash
./scripts/run/inspect/dashboard.sh
```

No ROS, no workspace, no X11 — Python's standard library and a serial port. It
runs over ssh, on a vehicle in a field, before anything else has been built.

```
 UGV  /dev/ttyACM0  fw 167dda0  protocol 1.1  up 679s

┌─ FUSED SOLUTION ──────────────────────┐ ┌─ GNSS ────────────────────────────────┐
│ latitude     -6.9351544               │ │ fix          GPS  (quality 1)         │
│ longitude    107.6503494      N       │ │ satellites   22   ████████████████████│
│ speed         0.05 m/s      W ↑ E     │ │ accuracy     2.45 m                   │
│ heading      356.8°           S    N  │ │ altitude     699.3 m                  │
│ accuracy σ    1.64 m                  │ │ rate          1.0 Hz                  │
└───────────────────────────────────────┘ └───────────────────────────────────────┘
┌─ IMU ─────────────────────────────────┐ ┌─ HEALTH ──────────────────────────────┐
│ rate         23.0 Hz                  │ │ filter       running                  │
│ gravity |a|   9.82 m/s²               │ │ e-stop       clear                    │
│ accel xyz      0.01   7.90  -5.83     │ │ worst loop   123 ms  (of 300 budget)  │
│ bad frames   0                        │ │ link         405 ok / 1 bad           │
└───────────────────────────────────────┘ └───────────────────────────────────────┘
```

Keys: `q` quit · `r` reset counters · `h` freeze.

**The four numbers worth knowing:**

| | |
|---|---|
| `gravity \|a\|` | Must read **9.81 at rest**. Anything else is a scale-factor error, which is invisible in every other reading and silently scales every acceleration the filter integrates. |
| `accuracy σ` | The filter's **own** estimate of how wrong it is. It grows while the receiver is out and the solution is pure dead reckoning — the dot keeps moving either way, and only this says whether to believe it. |
| `bad frames` | Should stay at 0. A rising count is a cable, or something blocking the loop long enough to overflow the UART. |
| `worst loop` | The **e-stop latency floor**, against the firmware's 300 ms command timeout. |

For a log, a CI job or a bug report — a screenshot of a live dashboard is not
something anyone can paste into an issue:

```bash
python3 ugv/tools/dashboard/ugv_dashboard.py --once --seconds 8
```

---

## 1b. One sensor at a time

Each of these does the whole job: it flashes the flight firmware if the board is
running something else, starts the micro-ROS agent itself, prints the readings
**and** opens the window. There is nothing to start first.

```bash
./scripts/run/module/imu.sh          # the numbers + artificial horizon and heading rose
./scripts/run/module/gps.sh          # the coordinates + the fix on an OpenStreetMap
./scripts/run/module/camera.sh       # capture + a window showing it
./scripts/run/module/lidar.sh        # the driver + the point cloud in rviz2
./scripts/run/module/lidar.sh --status   # what the SENSOR says: work state and HMS faults
```

Over ssh, where there is no display, they fall back to the readings on their own
— or ask for that explicitly:

```bash
./scripts/run/module/imu.sh --no-gui
./scripts/run/module/gps.sh --no-gui
./scripts/run/module/gps.sh --offline    # tile cache only, no network
./scripts/run/module/gps.sh --raw        # the receiver's own sentences, no ROS at all
```

**The IMU window** is the ten-second check with a picture: start it and **turn
the module in your hand**. The horizon must follow, immediately and in the right
direction. Watch `gravity |a|` — it must read 9.81 at rest.

**The map window** draws the accuracy circle to scale, so the dot and how much
to believe it arrive together. Drag to pan, wheel to zoom, double-click to follow
the vehicle again; `F` follow, `T` clear the track, `Q` quit.

Tiles are fetched once and cached in `~/.cache/ugv/tiles`, so a route driven
before works with no network at all — which is the case that matters on a
vehicle. Attribution is required by the OSM licence and is drawn on the map.

> Indoors the map shows nothing, and that is not a fault — the antenna needs
> sky. Read the fix quality in the status bar, not the map.

---

## 2. Each sensor, on its own

Each of these **flashes the board if it needs flashing**, then shows you the
thing. Bring the sensors up individually before `sensor_hub` on a new vehicle:
a fault found in `run/imu.sh` has exactly one suspect.

```bash
./scripts/run/module/imu.sh          # then TURN THE MODULE IN YOUR HAND
./scripts/run/module/gps.sh          # indoors, expect quality=0 — read the link= field
./scripts/run/inspect/diagnose.sh     # when something is wrong and you do not know what
```

**The ten-second IMU check needs no software.** Run `run/imu.sh`, pick the module
up, and turn it. The quaternion must follow. If it does, the wiring, the baud
rate, the framing, the scale factors and the module's internal fusion are all
correct — which is what has to be true before the IMU is worth fusing with
anything.

**GNSS indoors will read `quality=0, sats=0`.** That is not a fault, it is the
antenna having no sky view. What matters indoors is whether the rover is
*answering* — the board reports that separately.

> **RTK is off by default.** Standalone the receiver reports quality 1 at a
> couple of metres, which is enough to drive to a waypoint and enough to come
> home. The filter weights every fix by the accuracy its quality digit stands
> for, so nothing changes in software when a base station does arrive — the same
> fix simply pulls harder. Turn it on with
> `-DUGV_GNSS_USE_RTK=1` when a base is actually standing.

---

## 3. The vehicle, through ROS 2

```bash
./scripts/ugv.sh build            # once, after a clone
./scripts/run/operate/vehicle.sh          # flashes sensor_hub if needed, then the bridge
```

That publishes:

```
/ugv/imu/data      sensor_msgs/Imu           25 Hz
/ugv/gnss/fix      sensor_msgs/NavSatFix      1 Hz
/ugv/odom/fused    nav_msgs/Odometry         23 Hz
/ugv/fused_fix     ugv_msgs/FusedFix         23 Hz
/ugv/mcu_status    ugv_msgs/McuStatus         1 Hz
/diagnostics       diagnostic_msgs/…          1 Hz
```

In another shell:

```bash
./scripts/ugv.sh ros2 topic hz /ugv/imu/data      # should read 23–25
./scripts/ugv.sh ros2 topic echo /diagnostics     # one line per subsystem
```

### Visualise it

```bash
./scripts/run/inspect/rviz.sh
```

**On the laptop, not the vehicle.** The Jetson image is headless on purpose —
rviz2 and its Qt stack are over a gigabyte that would be carried through every
deploy and never rendered. Put both machines on the same `ROS_DOMAIN_ID` and
look at the vehicle over the network.

The config opens with the grid, the TF tree, the fused odometry (with its
covariance ellipse) and the LiDAR. The camera, IMU and costmap displays are in
the Displays panel, switched **off** — turn each on as that stage comes up.

> The fixed frame is `odom`, not `map`. Until [stage 3](algorithms.md#6-build-it-in-this-order)
> nothing publishes `map→odom`, and a config whose fixed frame does not exist
> shows an empty screen and a red error — which reads as *"nothing is working"*
> when in fact everything is.

---

## 4. LiDAR and cameras

```bash
./scripts/setup/assets/vendor_livox.sh    # once: clone and build the Livox driver
./scripts/run/module/lidar.sh --check     # the NETWORK first — the usual fault
./scripts/run/module/lidar.sh             # driver + rviz

./scripts/run/module/camera.sh --list     # which /dev/video* can actually capture
./scripts/run/module/camera.sh            # every camera that can capture
./scripts/run/module/camera.sh --devices 0,2,4

./scripts/run/module/vlm.sh               # the VLM server; asks it about a camera frame
./scripts/run/module/sam3.sh              # the VLM + SAM 3.1, live on the camera
```

**The LiDAR driver is vendored, not committed.** `vendor_livox.sh` clones
Livox-SDK2 and livox_ros_driver2 at pinned commits, builds the SDK into the
workspace — no `sudo`, no `/usr/local` — and puts the `package.xml` the driver
ships under another name into place. `./scripts/ugv.sh build` then picks it up.

**`--check` before anything else.** The MID-360 is an Ethernet device and needs
the host to hold an address on its subnet. If nothing does, `--check` now names
the interface it thinks the sensor is on and prints the exact command:

```
! NO interface holds a 192.168.1.x address — this is the problem
• 'eno1' is a wired interface that is UP with no IPv4 —
• on a machine with a LiDAR plugged in, that is almost always it.
      sudo ip addr add 192.168.1.5/24 dev eno1
```

**`--list` before starting a camera.** A UVC webcam registers *two* `/dev/video`
nodes and only one produces frames; the other is metadata and fails to open with
exactly the message a missing camera gives.

**The MID-360 is an Ethernet device.** `--check` verifies the host holds an
address on the sensor's subnet before you look anywhere else; that is the most
common reason a working LiDAR is silent.

Both publish a **health node**, because each device fails in a way that still
looks like working: a LiDAR that returns a tenth of the points, a camera that
publishes the same frame for ever while the topic keeps its rate. Neither raises
an error anywhere. Both are one line in `ros2 topic echo /diagnostics`.

---

## 5. Driving it

```bash
./scripts/run/operate/teleop.sh              # keyboard
./scripts/run/operate/teleop.sh --joy        # gamepad
```

The e-stop is separate and always available:

```bash
ros2 topic pub --once /ugv/estop std_msgs/Bool "{data: true}"
ros2 topic pub --once /ugv/estop std_msgs/Bool "{data: false}"   # release
```

> The firmware brakes to a stop on its own if `/cmd_vel` stops arriving for
> 300 ms — so **closing the teleop window stops the vehicle.** That is
> deliberate: a host that crashes and a window that is closed look identical
> from the board's side, and both must stop it.
>
> Releasing an e-stop does **not** re-arm the vehicle. It clears the latch, and
> motion resumes only when a fresh command arrives — a release cannot resume the
> motion that was interrupted.

---

## Which one when

| Symptom | Start with |
|---|---|
| Nothing works, no idea why | `./scripts/run/inspect/diagnose.sh` |
| A sensor is silent | `./scripts/run/inspect/diagnose.sh --wiring` |
| "Is the board alive?" | `./scripts/run/inspect/dashboard.sh` |
| "Is the position sane?" | dashboard — read `accuracy σ` |
| `ros2 topic list` shows nothing | `./scripts/run/inspect/dashboard.sh` first: is the *board* talking? |
| "Where is it on a map?" | `./scripts/run/inspect/rviz.sh`, on the laptop |
