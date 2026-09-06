# docker

Three images, one compose file, one command.

```bash
./scripts/setup/machine/pc.sh        # laptop / workstation
./scripts/setup/machine/jetson.sh    # Jetson Xavier NX
./scripts/setup/machine/dgx.sh       # DGX Spark

./scripts/ugv.sh             # then, every day: a shell in the right one
```

**Nothing but Docker goes on the host.** Not ROS, not PlatformIO, not CUDA, not a
cross-compiler.

---

## Hardware → dependency audit

Every device on this vehicle, and what carries it. This table is the answer to
*"is Docker set up correctly for the hardware I use?"* — if a device is missing
from it, its dependency is missing from the image.

| Device | Where it attaches | Dependency | Image | Provided by |
|---|---|---|---|---|
| **STM32 Nucleo-G474RE** | USB (ST-LINK V3E, `0483:374e`) | PlatformIO + arm-none-eabi | all three | venv at `/opt/pio-venv` |
| | | `stlink-tools`, `libusb-1.0-0`, `udev` | dev | apt |
| | | `/dev/ugv_mcu` + `dialout` | host | `scripts/setup/machine/udev.sh` |
| **Yahboom MRA02 IMU** | USART3 → the MCU | none on the host | — | decoded in firmware |
| **DFRobot GNSS-RTK rover** | USART1 → the MCU | `DFRobot_RTK_LoRa` | — | PlatformIO `lib_deps` |
| **Livox MID-360** | Ethernet | **Livox-SDK2** | all three | `deps/install_livox_sdk.sh` |
| | | `livox_ros_driver2` | workspace | vendored — see below |
| | | `ethtool`, `iproute2` | dev | apt |
| | | `pcl-ros`, `pcl-conversions` | full | apt |
| **4 × Arducam IMX900** | USB / MIPI | `v4l2-camera`, `camera-info-manager` | all three | apt |
| | | `v4l-utils`, `libv4l-dev` | dev | apt |
| | | `camera-calibration`, `image-proc` | full | apt |
| **Inference (both GPUs)** | — | CUDA + **TensorRT** | dev, dgx | CUDA base + `libnvinfer-dev` |
| | | mounted from the host | jetson | `runtime: nvidia` |
| | | PyTorch (training only) | dev, dgx | `deps/install_torch.sh` |
| **micro-ROS** (if adopted) | serial → the MCU | `micro_ros_agent` | all three | `deps/install_microros_agent.sh` |
| **Starlink Mini / 4G modem** | Ethernet / USB | `iproute2`, `iperf3` | dev | apt |
| | | `modemmanager`, `libqmi-utils` | dev | apt |
| **RF 2.4 GHz radio** | → the MCU | `mavros` *(optional)* | full | apt |

### Two that are deliberately **not** in the image

**`livox_ros_driver2`** is vendored into the workspace, not installed. It must be
compiled against the ROS distribution in the image, and there is no binary for
every distro/arch pair we target.

```bash
cd ugv/src/high_level/sensing
git clone --depth 1 -b $ROS_DISTRO https://github.com/Livox-SDK/livox_ros_driver2.git
./scripts/ugv.sh build
```

**CUDA and TensorRT on the Jetson.** They are *mounted from the host* by the
NVIDIA container runtime — that is what `runtime: nvidia` does. Installing them
in the image would shadow the host's with a mismatched pair, and the symptom is a
CUDA context that fails at **runtime**, not at build time.

```bash
# inside the Jetson container
ls /usr/lib/aarch64-linux-gnu/tegra
python3 -c "import tensorrt; print(tensorrt.__version__)"
```

Because of this, build the workspace **inside a running container** on the
Jetson, never during the image build — `ugv_segmentation` looks for TensorRT with
`find_library` at configure time, and during an image build it is not there yet.

---

## The three images

| | `ugv:dev` | `ugv:jetson` | `ugv:dgx` |
|---|---|---|---|
| Base | `nvidia/cuda:12.6.3-devel-ubuntu22.04` | `dustynv/ros:humble-…-l4t-r35.x` | `nvcr.io/nvidia/cuda:13.0.1-…-ubuntu24.04` |
| Arch | x86_64 | aarch64 | aarch64 |
| ROS 2 | **Humble** | **Humble** | **Jazzy** |
| Profile | `full` | `base` (headless) | `full` |
| CUDA / TensorRT | installed | from the host | installed |
| PyTorch | yes (`cu126`) | no — see below | yes (`cu130`) |
| PlatformIO | yes | no | yes |

### Why Humble on the Jetson but Jazzy on the Spark

Ubuntu 20.04 (JetPack 5.1.x) has **no Humble binaries** — its distributions are
Foxy and Galactic, both end-of-life. The three ways out:

| | |
|---|---|
| Run Foxy on the Jetson | Two ROS distributions, and the vehicle runs the one that stopped getting fixes in 2022. |
| Build Humble from source | Two to four hours per image, repeated after every base change. It works; it is just expensive enough that people stop rebuilding, and an image nobody rebuilds is one nobody patches. |
| **`dustynv/ros`** | NVIDIA's Jetson-containers project already does exactly that build and publishes it. Same work, done once, by the people who maintain the base. |

Ubuntu 24.04 (DGX OS 7) *does* have a native distribution — Jazzy — so paying the
from-source cost there would buy nothing.

**Two distributions is a real cost.** It is affordable because the Jetson and the
Spark are *alternative brains for one vehicle*, never two halves of one — so
nothing has to interoperate over DDS between them, which is where cross-distro
normally becomes painful. It demands that our own code stay distro-agnostic, and
`.github/workflows/ci.yml` builds **both**, so the day someone writes something
Jazzy-only the Humble job fails on the pull request rather than on the vehicle.

### Pinning the L4T tag

The tag **must** match the JetPack on the device. A container built against a
different `r35.x` than the host driver gets a CUDA context that fails at runtime,
not at build time.

```bash
cat /etc/nv_tegra_release      # -> # R35 (release), REVISION: 4.1
```

`scripts/lib/platform.sh` reads it and sets `L4T_TAG` automatically.

### Why PyTorch is off on the Jetson

Jetson wheels come from **NVIDIA's** index and must match the JetPack; a
`pytorch.org` aarch64 wheel installs, imports, and cannot see the GPU. And
inference on the vehicle goes through TensorRT on the DLA regardless — a PyTorch
model in the control loop on a Xavier is roughly an order of magnitude slower
than the same network as an engine.

`TORCH_VARIANT` **must** match `CUDA_TAG`. A `cu126` wheel on a CUDA 13 image
imports fine and fails at the first kernel launch, which on Blackwell looks like
a hardware problem and is not.

---

## What the compose file does, and why

| Setting | Why |
|---|---|
| `network_mode: host` | ROS 2 discovery is multicast, and a bridged Docker network silently drops it. The symptom is `ros2 topic list` showing nothing from a node you can see running — an afternoon, exactly once. |
| `ipc: host` | Required for ROS 2 shared-memory transport. |
| `HOST_UID` / `HOST_GID` | The entrypoint remaps the container user to yours. Without it `colcon build` leaves **root-owned** `build/` and `install/` in the bind mount, and the next build fails with a permission error that has nothing to do with the code. |
| `device_cgroup_rules` | Character devices that appear *later* are visible, so hot-plugging the board does not need a container restart. `166` is USB ACM (the ST-LINK VCP), `188` is USB serial. |
| Named volumes for `build`/`install` | A Jetson's arm64 objects and a laptop's x86_64 objects cannot share a directory. Also keeps ccache and the PlatformIO toolchain across `docker compose down`. |
| `/run/udev:ro` | Lets the container resolve `/dev/ugv_mcu` and read the group that owns it. |
| `restart: unless-stopped` | A vehicle comes back after a power cut. `unless-stopped` rather than `always`, so a deliberate stop during maintenance stays stopped. |

---

## Layout

```
docker/
├── docker-compose.yml       three services, one set of shared anchors
├── Dockerfile.dev           x86_64 · Humble · CUDA 12 · TensorRT · PyTorch
├── Dockerfile.jetson        aarch64 · Humble · L4T r35 · headless
├── Dockerfile.dgx           aarch64 · Jazzy · CUDA 13
├── entrypoint.sh            ROS sourcing, uid remap, dialout
└── deps/
    ├── ros_base.txt         packages the workspace needs to build and run
    ├── ros_full.txt         + Nav2, rviz2, teleop, calibration
    ├── install_ros_deps.sh  reads those lists for ${ROS_DISTRO}
    ├── install_livox_sdk.sh Livox-SDK2 for the MID-360
    ├── install_microros_agent.sh
    └── install_torch.sh     wheel index matched to the image's CUDA
```

The package lists are **data, not Dockerfile lines**. Three images with three
hand-maintained `apt-get install` lines is how a package ends up on the laptop
and missing on the Jetson.

---

## Troubleshooting

**`AMENT_TRACE_SETUP_FILES: unbound variable`** — ROS's `setup.bash` reads
variables it never defaults, so `set -u` kills it. The entrypoint turns `-u` off
across the sourcing and back on after; if you write a script that sources ROS,
do the same (`scripts/lib/common.sh` has `source_ros` for this).

**Files owned by root in your checkout** — the container ran without
`HOST_UID`. Use `./scripts/ugv.sh`, which passes it.

**`ros2 topic list` is empty but nodes are running** — `network_mode: host` is
missing, or `ROS_DOMAIN_ID` differs between the two shells.

**The board is not visible in the container** — check the host first
(`ls -l /dev/ttyACM0`), then that you are in `dialout`. The container inherits
the host's device node; it cannot create one.

**`docker compose build` is slow every time** — you are hitting
`docker_clean --all`, or the build context is large. The context is `docker/`
only; the repository is bind-mounted at run time, never copied in.
