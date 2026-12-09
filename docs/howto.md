# How to run it: task by task

This is the current vehicle: DGX Spark, CUAV V6X, Teensy, MID-360, IMX900, and
the Android GCS. Every section is one task, laid out the same way:

- the command;
- what you should see;
- what to do if you don't.

## Three things to know first

**1. Everything runs in Docker, and the scripts take you there.** You run every
script from the repository root, on the host, in a plain terminal: there is
nothing to activate first (no `source`, conda or venv). A script that needs ROS,
torch or numpy re-launches itself inside the `ugv:dgx` container, with the same
arguments. Nothing but Docker is installed on the machine.

```bash
./scripts/ugv.sh                       # a shell inside the container
./scripts/ugv.sh ros2 topic list       # one command inside it, then back
```

If a script prints *"this terminal predates your docker group — re-running with
it"*, that is expected after `dgx.sh` adds you to the `docker` group. A terminal
opened before that does not have the group yet, so the script re-runs itself
under `sg docker` and carries on. Log out and back in once and the message goes
away.

**2. Go up the tree, never start at the top.** `run/module/*` brings up one
thing, `run/system/*` several. On a new vehicle, or after anything changed, check
each module before the system that uses it. A launch of eight nodes that shows
nothing has eight suspects.

**3. Every script explains itself.**

```bash
./scripts/run/module/fcu.sh --help
```

## Which script, for what

| I want to… | Run | Section |
|---|---|---|
| set up a new DGX | `setup/machine/dgx.sh --models` | [1](#1-set-up-a-dgx) |
| build after changing code | `ugv.sh build` | [2](#2-build-test-shell) |
| run the tests | `ugv.sh test` | [2](#2-build-test-shell) |
| check the V6X, GPS and IMU | `run/module/fcu.sh --probe` | [3](#3-the-cuav-v6x-gps-and-imu) |
| keep QGroundControl open while the node runs | close QGC, start the node, reopen QGC | [3](#3-the-cuav-v6x-gps-and-imu) |
| check the LiDAR | `run/module/lidar.sh --check` | [4](#4-lidar-and-camera) |
| check a camera | `run/module/camera.sh --list` | [4](#4-lidar-and-camera) |
| run LiDAR odometry | `run/system/fastlio2.sh` | [5](#5-where-is-the-vehicle) |
| start, test or stop the VLM | `run/module/vlm.sh` | [6](#6-the-vlm) |
| watch the VLM + SAM 3.1 on the camera | `run/module/sam3.sh` | [7](#7-sam-31) |
| both of those in one command | `run/system/camera_autonomous.sh` | [7](#7-sam-31) |
| see the semantic elevation map work, no hardware | `run/system/terrain.sh --check` | [8](#8-the-semantic-terrain-map) |
| run the map on the simulator | `run/sim/forest.sh`, `fastlio2.sh --sim`, `terrain.sh --sim` | [8](#8-the-semantic-terrain-map) |
| run the whole semantic terrain stack | `run/system/semantic_terrain.sh` | [8](#8-the-semantic-terrain-map) |
| drive from the Android GCS | `run/operate/gcs_bridge.sh` | [9](#9-drive-it) |
| emergency stop | `ros2 topic pub … /ugv/estop …` | [9](#9-drive-it) |
| drive from the operator console (GCS), or run missions | `run/operate/gcs.sh` | [10](#10-let-autonomy-drive) |
| let autonomy drive | `drive.sh --calibrate` once, then `gcs.sh` | [10](#10-let-autonomy-drive) |
| switch between Starlink and 4G | `setup/machine/gateway_switcher.sh` | [11](#11-network-starlink-and-4g) |
| watch the Dahua camera | `tools/gui/rtsp_view.py` | [12](#12-the-dahua-rtsp-camera) |
| record a drive | `ros2 bag record` | [13](#13-record-a-drive) |
| find out what's wrong | the table at the end | [14](#14-when-something-is-wrong) |

---

## 1. Set up a DGX

```bash
./scripts/setup/machine/dgx.sh --models
```

This adds you to the `docker` and `dialout` groups and registers the NVIDIA
runtime. It then pulls NVIDIA's vLLM image, builds `ugv:dgx` on top of it, and
fetches SAM 3.1 and Cosmos-Reason2-8B. Every step resumes, so if something fails
on a bad link, run it again.

**Before `--models`**, accept the licences in a browser, logged in to Hugging
Face: [facebook/sam3.1](https://huggingface.co/facebook/sam3.1) and
[nvidia/Cosmos-Reason2-8B](https://huggingface.co/nvidia/Cosmos-Reason2-8B). Then
give this machine a token:

```bash
hf auth login            # or put a read token in ~/.cache/huggingface/token
```

**Models only, or a different one:**

```bash
./scripts/setup/assets/fetch_semantic_models.sh --sam-only
./scripts/setup/assets/fetch_semantic_models.sh --vlm-only --vlm nvidia/Cosmos-Reason2-8B
```

> On the vehicle's 4G link this is the better part of a day (about 0.5 MB/s,
> measured). On a wired network it takes minutes. `docker pull` keeps finished
> layers, and `hf_fetch.py` keeps finished byte ranges, so nothing already
> downloaded is lost.

## 2. Build, test, shell

```bash
./scripts/ugv.sh build                     # the whole workspace
./scripts/ugv.sh build ugv_fcu ugv_terrain # just these, and what they depend on
./scripts/ugv.sh test                      # every suite, in the container
./scripts/ugv.sh                           # a shell in the container
```

**When to rebuild.** Python files and YAML in `config/` are symlinked, so an edit
takes effect the next time the node starts. You need a rebuild for a **new**
file, a changed `.msg`, or C++.

**The fast tests** need no ROS and no GPU, and each runs in about a second. The
first two need nothing but Python, so they run straight on the host:

```bash
python3 ugv/src/high_level/sensing/ugv_fcu/test/test_conversions.py        # NED/ENU frames, GPS
python3 ugv/src/high_level/control/ugv_gcs_bridge/test/test_channels.py    # GCS mapping == the Pi's
```

The others need numpy, CuPy and the GPU, which the container has and the host
does not:

```bash
./scripts/ugv.sh python3 /workspace/ugv/src/high_level/perception/ugv_semantics/test/test_semantics.py
./scripts/run/system/terrain.sh --test      # the semantic elevation map: 34 tests, GPU
./scripts/run/system/terrain.sh --check     # the map node end to end, no hardware
```

## 3. The CUAV V6X, GPS and IMU

**Is it talking?** This needs no ROS. It runs on the host if pymavlink is there,
and in the container otherwise:

```bash
./scripts/run/module/fcu.sh --probe
```

You should see, once a second:

```
hb yes | imu  99.9 Hz | att  99.9 Hz | gps 5.0 Hz | rpy_enu -0.8 0.9 92.3 | acc_flu -0.18 -0.13 9.80 | 3D 16sat -6.9350276,107.6503744 ±5.0m
```

| Field | Healthy |
|---|---|
| `imu` | about 100 Hz. The first 2 s read about 74 Hz, until the rate request lands |
| `rpy_enu` | yaw 90 when facing **north**, 0 facing east. Roll and pitch near 0 when level |
| `acc_flu` | about **+9.8** on z at rest |
| `gps` | the receiver's own rate (5 Hz here). `no fix` indoors is the sky, not a fault |

**As ROS topics:**

```bash
./scripts/run/module/fcu.sh                         # leave it running
./scripts/ugv.sh ros2 topic hz /ugv/imu/data        # in another terminal: about 100
./scripts/ugv.sh ros2 topic echo /ugv/gnss/fix --once
./scripts/ugv.sh ros2 topic echo /diagnostics       # mode, armed, sats, hdop, rates
```

**QGroundControl at the same time.** A USB serial port has one owner. Close QGC,
start the node, then reopen QGC. It finds the vehicle on UDP 14550 by itself,
because the node relays MAVLink both ways. With QGC still open, the node says
`Device or resource busy`.

## 4. LiDAR and camera

```bash
./scripts/run/module/lidar.sh --check        # the network first: the usual fault
./scripts/run/module/lidar.sh                # driver + point cloud in rviz

./scripts/run/module/camera.sh --list      # which /dev/video* can capture
./scripts/run/module/camera.sh --devices 0  # on ROS 2: /ugv/cam/index_0/image_raw, + a window
```

The MID-360 is an Ethernet device at 192.168.1.125, and this machine needs
192.168.1.5 on the port it is on. On the DGX that port is `enP7s7`, shared with
the vehicle network (profile `pindad-bridge`, 192.168.50.1), so 192.168.1.5 is
a second address in that profile: `lidar.sh --setup-net` puts it there,
permanently, without taking the port down. `--check` finds the sensor by
discovery when the address is missing and names the port. The motor is parked
(standby) whenever the script exits.

The sensor hangs upside down on the rear hoop; rviz draws the cloud in
`base_link`, where the URDF turns it the right way up.

The Arducam (IMX900) is a USB 3 camera. On a USB 2 link it offers one mode,
2064x1552 at 5 fps, and `camera.sh` warns about it: use a USB 3 cable straight
into a DGX USB-C port, with no USB 2 hub, extension or adapter in between.

## 5. Where is the vehicle?

```bash
./scripts/run/system/fastlio2.sh          # LiDAR-inertial odometry + rviz
./scripts/run/system/localization.sh      # + the V6X's GPS: map -> odom
./scripts/run/system/fastlio2.sh --save-map    # ...and keep the map in outputs/map_pcd/
./scripts/run/inspect/map.sh              # look at a saved map
```

`fastlio2.sh` starts the LiDAR in the mode FAST-LIO2 needs, and bridges its
frames to `odom → base_link`.

## 6. The VLM

The VLM server is vLLM serving Cosmos-Reason2-8B in its own container, on
`127.0.0.1:8000`, in FP8 as the plan has it:

```bash
./scripts/run/module/vlm.sh              # start (if needed), wait, ask it about the camera
./scripts/run/module/vlm.sh --check      # ask a server that is already up
./scripts/run/module/vlm.sh --sample     # ...about the bundled photo instead of the camera
./scripts/run/module/vlm.sh --logs       # its log
./scripts/run/module/vlm.sh --stop       # stop it; frees about 36 GB of memory
./scripts/run/module/vlm.sh --model Qwen/Qwen3-VL-8B-Instruct   # another model, same API
```

It takes one frame from the camera (kept as `outputs/vlm/camera.jpg`, so you
can see what it was asked about), sends it, and prints the terrain table it
answers, then `RESULT: every answer parsed`:

```
── Arducam Arducam B0627 USB3 3.2MP (the frame: outputs/vlm/camera.jpg)  2064x1552
  [first]  4.15 s  scene='Forest path with trees and sunlight'
      0.30 * dirt path
      0.00   trees
  [warm]   3.60 s ...
```

`*` marks the preferred surface; risk runs from 0 (ideal) to 1 (never). Expect
**about 4 s per answer**: decoding is bound by memory bandwidth, and FP8 halves
the bytes per token (it was 9–14 s in BF16). `UGV_VLM_QUANT=` (empty) serves
BF16 instead. The camera must be free: with `sam3.sh` holding it, the check
says so and uses the sample photo.

The first start compiles for a few minutes; later starts reuse the cache. The
server runs **offline** by design, so the model must already be downloaded
(section 1). To ask about a picture of your own, put it under the repository
(the container sees only that; `outputs/` is ignored by git):

```bash
cp ~/Pictures/trail.jpg outputs/
./scripts/ugv.sh python3 /workspace/ugv/tools/semantics/vlm_check.py /workspace/outputs/trail.jpg
```

The answers are only as good as the scene: pointed at a desk, it will still
describe "a path with trees". It is prompted for terrain, from a vehicle.

## 7. SAM 3.1

The plan's semantic loop, live on the camera, in one OpenCV window:

```bash
./scripts/run/system/camera_autonomous.sh       # the VLM server (started if needed) + this, one command
./scripts/run/module/sam3.sh                    # the VLM's labels, SAM 3.1 segmenting them
./scripts/run/module/sam3.sh --no-vlm           # the fixed terrain labels only
./scripts/run/module/sam3.sh --labels person chair=0.6 floor=0.1   # your own labels, =risk
./scripts/run/module/sam3.sh --device 2         # another camera
```

The VLM (section 6) looks at the camera whenever the scene changes — the same
novelty check `vlm_node` uses on the vehicle — and answers which terrain is in
view and how risky each is. SAM 3.1 segments exactly those labels on every
frame it can. Until the VLM answers, or with no server running, SAM uses the
fixed labels from `ugv_semantics/config/semantics.yaml`; start `vlm.sh` in
another terminal and the window picks it up by itself.

![The VLM + SAM 3.1 window](img/sam3_live.png)

- **Top:** what the VLM said (scene, advice), and how long ago. "asking
  again" while it looks at a newer frame.
- **Left:** the labels, with risk and how many instances SAM found. "labels
  from VLM" or "fixed labels" says which.
- **Bottom:** SAM's rate, the camera's rate, and how old the masks are.
- While SAM 3.1 loads (about 6 s; longer while the VLM is busy), a countdown.

| key | does |
|---|---|
| `v` | ask the VLM now |
| `r` | colour by risk (green safe -> red dangerous) instead of by label |
| `a` | aligned: show the exact frame SAM saw, so masks never lag the video |
| `s` | save a snapshot to `outputs/sam3/live_<time>.png` |
| `q` / `Esc` | quit (closing the window also works) |

Needs the desktop: on the DGX's own screen, or `export DISPLAY=:1` in an SSH
session. Without one it does `--frame` by itself:

```bash
./scripts/run/module/sam3.sh --frame            # one camera frame: timed, overlay written
./scripts/run/module/sam3.sh --sample           # the bundled photo (no camera needed)
./scripts/run/module/sam3.sh outputs/trail.jpg --labels "dirt trail=0.1" "mud puddle=0.8"
```

Those write `outputs/sam3/<name>_overlay.png` (labelled pixels tinted green to
red by risk) and `_risk.png`, and print the timing: one backbone pass, then
~37 ms per label.

This is a test with no ROS. On the vehicle the same loop is two nodes,
`vlm_node` and `risk_segmentation_node` (section 8).

Expect **2.4–3.3 Hz** (175 ms backbone + ~37 ms per label; 3 labels ≈ 3.3 Hz,
8 ≈ 2.2 Hz). The Arducam IMX900 gives **only 5 fps** when it is connected at USB 2.0
(480 Mb/s): it then offers just one mode, uncompressed YUYV 2064x1552. A USB-C
to USB-C cable is often USB 2.0 only. Check what the camera got:

```bash
for d in /sys/bus/usb/devices/*; do grep -qs Arducam $d/product && cat $d/speed; done   # 5000 = USB 3
```

If the camera drops off USB, the window freezes on the last frame under a red
"lost, reconnecting" banner and resumes by itself when the camera comes back.
The bottom bar counts the drops ("USB drops N"). It can resume because
`sam3.sh` opens the camera by its `/dev/v4l/by-id/...` name, which follows it
to whatever `/dev/videoN` it comes back as. If the count keeps rising, the
cable is marginal. The kernel log shows `Non-zero status (-71)` (a USB protocol
error) just before each `USB disconnect`:

```bash
sudo journalctl -k --since "-10min" | grep -E "usb 3-|uvcvideo"
```

## 8. The semantic terrain map

The map is **elevation_mapping_cupy** (ETH), as the plan has it: its GPU height
filter, and the camera's risk fused into its semantic (MEM) layer. It is
vendored at a pin and used as a library inside `ugv_terrain`; its own ROS 2 node
is not used, and
[semantic_navigation.md](semantic_navigation.md#how-the-lidar-and-the-camera-become-one-map)
says why. Once, on a new machine:

```bash
./scripts/setup/assets/vendor_elevation_mapping.sh   # the source, at the pin, + the CuPy wheel
./scripts/ugv.sh image                               # CuPy into the image
./scripts/ugv.sh build
./scripts/run/system/terrain.sh --check              # PASS / FAIL, no hardware
```

`--check` runs the real node on what the upside-down MID-360 on the rear hoop
would return (ray-cast from the URDF: the ground, a rock, the vehicle's own
deck) and a risk image, and checks the costmap it publishes: the rock lethal,
the camera's risk on the right sides, the ground behind the deck unknown, the
vehicle not mapped as an obstacle, and the update time.

On the simulator, the same nodes on simulated scans:

```bash
./scripts/run/sim/forest.sh --headless
./scripts/run/system/fastlio2.sh --sim --no-gui
./scripts/run/system/terrain.sh --sim
```

The simulated vehicle does not drive on the DGX's Gazebo (Harmonic) yet — its
pose stays put while `/sim/odom` counts metres — so this shows the map from a
standing start.

The LiDAR and the camera hang on the rear hoop: the MID-360 upside down, the
IMX900 3 cm above it, the CCTV camera 15 cm below it. Once they are mounted,
and before the map can be trusted:

```bash
./scripts/ugv.sh python3 /workspace/ugv/tools/urdf/mount.py report   # what the URDF says
./scripts/run/module/lidar.sh --mount-check     # vehicle on level ground: real height and tilt
./scripts/run/module/camera.sh --calibrate      # the lens, with a printed checkerboard
```

The mount check prints the lines to paste into `ugv.urdf.xacro`. Everything
else (FAST-LIO2's TF bridge, the map's self-filter, the deck occlusion) follows
from the URDF by itself. Then run `test_geometry_consistency.py` in the
container; it says if a config fell behind. The whole story is in
[the sensor cluster on the rear hoop](semantic_navigation.md#the-sensor-cluster-on-the-rear-hoop).

```bash
./scripts/run/module/vlm.sh                    # on the host, first
./scripts/run/system/semantic_terrain.sh       # everything else
```

The second command starts FAST-LIO2 (and with it the LiDAR), the V6X node, the
URDF, the camera, the VLM and SAM 3.1 nodes, the terrain map and the GCS bridge.
Anything already running is left alone. One Ctrl-C stops what it started.

| Variant | Command |
|---|---|
| SAM 3.1 with fixed labels only (no VLM) | `semantic_terrain.sh --no-vlm` |
| LiDAR geometry only | `semantic_terrain.sh --geometry` |
| Without the GCS bridge | `semantic_terrain.sh --no-gcs` |

**Look at it:**

```bash
./scripts/run/inspect/rviz.sh
```

Set the Fixed Frame to `odom`, then add:

| Display | Topic | Shows |
|---|---|---|
| Map | `/ugv/terrain/costmap` | the cost Nav2 will read; grey = unknown |
| GridMap | `/ugv/terrain/grid_map` | elevation, risk, geometric_cost, cost in 3-D (`gridmap_layers` in terrain.yaml picks them) |
| Image | `/ugv/semantics/overlay` | what SAM 3.1 found |

## 9. Drive it

```bash
./scripts/run/operate/gcs_bridge.sh            # Android GCS -> Teensy + V6X
./scripts/run/operate/gcs_bridge.sh --verbose  # print every channel packet
```

This is what the Raspberry Pi used to do, with the same ports and packets. Point
the Android GCS at the DGX's address on UDP 4210. `semantic_terrain.sh` starts
this bridge too, so run one or the other.

**Emergency stop.** It stays on until you release it explicitly:

```bash
./scripts/ugv.sh ros2 topic pub --once /ugv/estop std_msgs/msg/Bool "{data: true}"
./scripts/ugv.sh ros2 topic pub --once /ugv/estop std_msgs/msg/Bool "{data: false}"   # release
```

**What it does when things go quiet.** If the GCS is silent for 0.5 s, the
Teensy is told gear N, throttle 0, fire off, and the turret holds where it is.
The V6X gets zeros. The bridge sends to the Teensy 20 times a second either way,
so "stop" always arrives.

**Is it working?**

```bash
./scripts/ugv.sh ros2 topic echo /diagnostics
```

Look at `source`. It reads `gcs` while you drive, and `silent -> stop` otherwise.

## 10. Let autonomy drive

The tracks are driven by the **drive Teensy** (`scripts/low_level_control/RE_UGV_UART/combined`,
moved into its `src/` and flashed; USB name `UGV-DRIVE`) through `ugv_drive`. The remote always wins: the Teensy
hands the drive to the DGX only while the remote is on, gear switch at N and
sticks at rest. Everything in [missions.md](missions.md); the short version:

```bash
./scripts/run/operate/drive.sh --check       # the Teensy answers?
./scripts/run/operate/drive.sh --calibrate   # once, open ground: what the sticks do in m/s (FAST-LIO2)
./scripts/run/operate/gcs.sh                 # everything (autonomy.sh) and the console, one command
./scripts/run/operate/gcs.sh --teleop        # lighter: drive, missions, camera, rosbridge, the console
```

The console (`ugv/tools/gcs`; on another machine `gcs.sh --host <dgx>`):
TELEOPERATION to drive from it, or AUTONOMOUS, points on the map → **PLAN ROUTE** → **START**.
Closing it stops what `gcs.sh` started; the remote has the tracks again.
Without the calibration AUTO is refused; MANUAL works.

Without the console:

```bash
ros2 topic pub --once /ugv/drive/mode std_msgs/String "{data: MANUAL}"   # RC MANUAL AUTO HOLD
ros2 topic echo /ugv/drive/state
```

## 11. Network: Starlink and 4G

The Pi's `gateway_switcher.py` (Dec 2026: the VLAN layout on the TL-SG108E),
in [`ugv/tools/network/gateway_switcher.py`](../ugv/tools/network/gateway_switcher.py):

| | VLAN | this machine | router |
|---|---|---|---|
| Starlink | 10, untagged on `--dev` | 192.168.1.150/24 | 192.168.1.1 |
| 4G (Orbit) | 20, tagged: `<dev>.20` | 192.168.8.150/24 | 192.168.8.1 |
| IP cameras | 10, with 4G-looking addresses | 192.168.8.161 front (CCTV), .162 zoom, .163 rear: a /32 route each through `--dev` | |

Starlink first; 2 failed internet checks in a row (every 3 s) and it moves to 4G,
and back to Starlink after 3 good ones, unless 4G was chosen by hand. It **takes
over the default route**, so test it first; `--dev` is the port the switch is on
(the Pi's `eth0`, the DGX's `enP7s7`; `ip -br link`):

```bash
./scripts/setup/machine/gateway_switcher.sh --dry-run --dev enP7s7     # prints, changes nothing
sudo ./scripts/setup/machine/gateway_switcher.sh --run --dev enP7s7    # for real, in this terminal
sudo ./scripts/setup/machine/gateway_switcher.sh --dev enP7s7          # as a service, from boot
./scripts/setup/machine/gateway_switcher.sh --status                   # what it is doing
journalctl -u ugv-gateway-switcher -f
```

Without the switcher (no VLANs: the cameras, the LiDAR and the DGX on the switch's
plain ports, as on Dec 8), the DGX needs an address of its own on 192.168.8.0/24
to reach the cameras (.161 front CCTV, .162 zoom, .163 rear) and the Teensy (.177); .150 was
the Pi's. Take it out again (`-ipv4.addresses`) once the switcher's VLANs are in use:

```bash
nmcli con modify pindad-bridge +ipv4.addresses 192.168.8.150/24 && nmcli dev reapply enP7s7
ping -c1 192.168.8.161; ping -c1 192.168.8.163
```

**Wi-Fi (the DGX, Dec 2026):** Starlink and the 4G router are Wi-Fi networks, NetworkManager profiles `UGV` and
`Tselhome-1837` (Tselhome has no DHCP: the DGX uses 192.168.8.234 with a route to its router 192.168.8.1;
both profiles route their router over Wi-Fi, since the wired port also carries 192.168.1.x and 192.168.8.x).
The DGX's one radio joins one or the other; no root needed to run it, root for the boot service:

```bash
./scripts/setup/machine/gateway_switcher.sh --run --wifi wlP9s9    # in this terminal
sudo ./scripts/setup/machine/gateway_switcher.sh --wifi wlP9s9     # as a service, from boot
./scripts/setup/machine/gateway_switcher.sh --ask 4g               # or starlink, or --status
```

It answers UDP 5005 (the desktop console) and HTTP 5006 (the phone APK). Only the network in use can be
checked: down for 2 checks, it moves to the other one if that is in range; back to Starlink only by hand.

The console and the Android app switch it as before, with
`{"action": "switch_gateway", "provider": "starlink"}` on UDP 5005; it answers
with its state, and `{"action": "status"}` asks for only that. The differences
from the Pi's file, and why, are at the top of the script.

For a tablet reaching the vehicle over Starlink, see `setup/machine/starlink.sh`
(Tailscale) in the [README](../README.md#over-starlink-to-a-phone-or-tablet).

## 12. The Dahua RTSP camera

```bash
./scripts/ugv.sh python3 /workspace/ugv/tools/gui/rtsp_view.py \
    --url 'rtsp://USER:PASS@192.168.1.108:554/cam/realmonitor?channel=1&subtype=1'
```

This is the Pi's `gstreamer_stream.py`, and it reconnects when the stream drops.
`--no-gui` prints the frame rate only, for ssh. The password goes in the
command, never in the source file.

## 13. Record a drive

Logs are what a later fine-tune of SAM or the VLM learns from. Record into
`outputs/`, which git ignores:

```bash
./scripts/ugv.sh ros2 bag record -s mcap -o /workspace/outputs/bags/$(date +%F_%H%M) \
    /ugv/imu/data /ugv/gnss/fix /cloud_registered_body /tf /tf_static \
    /ugv/cam/front/image_raw/compressed /ugv/semantics/terrain /ugv/terrain/costmap
```

## 14. When something is wrong

| Symptom | Likely cause | Do this |
|---|---|---|
| `Device or resource busy` on the V6X | QGroundControl has the port | close QGC; reopen it after the node starts |
| probe: `hb NO` | wrong port, or the board is booting | `ls /dev/serial/by-id/`; wait 10 s after power-up |
| probe: `acc_z` not about 9.8 at rest | wrong board orientation on the FCU | set `SENS_BOARD_ROT` in QGC, not the URDF |
| yaw is off by a fixed angle | the compass is near the motors | calibrate it in QGC; raise `yaw_stddev_deg` |
| `ros2 topic list` shows nothing | the host and container use different DDS | run it through `./scripts/ugv.sh ros2 …` |
| `vlm.sh`: "is not downloaded" | the server is offline by design | `fetch_semantic_models.sh --vlm-only` |
| `vlm.sh`: the container exits | out of memory, or the model is missing | `vlm.sh --logs`; try `UGV_VLM_GPU_MEM=0.25` |
| SAM: "no usable SAM 3 checkpoint" | licence or token | section 1, then `fetch_semantic_models.sh --sam-only` |
| terrain costmap all grey | no `odom → base_link`, or no scan | `./scripts/ugv.sh ros2 run tf2_ros tf2_echo odom base_link`; is FAST-LIO2 running? |
| costmap has no semantic cost | no risk image, or no camera TF | `ros2 topic hz /ugv/semantics/risk`; the URDF must be running (`description:=true`) |
| the Teensy does nothing | not on the DGX's network | `ping 192.168.8.177`; check `teensy_host` in `gcs_bridge.yaml` |
| the GCS drives nothing | wrong address or port | `gcs_bridge.sh --verbose` shows every packet; the GCS must send to the DGX's IP on 4210 |
| the image build fails | a dropped download | run `./scripts/setup/machine/dgx.sh` again; it resumes |
