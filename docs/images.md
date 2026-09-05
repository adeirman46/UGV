# Container images

Three devices, three bases, one reason: **whoever built the base should own the
hard parts.**

| | Base | What it already contains |
|---|---|---|
| Laptop / workstation | `nvidia/cuda:12.6.3-devel-ubuntu22.04` | CUDA only |
| Jetson Xavier NX | `dustynv/ros:humble-ros-base-l4t-${L4T_TAG}` | ROS 2 + CUDA + PyTorch, **L4T-matched** |
| DGX Spark | `nvcr.io/nvidia/cuda:13.0.1-devel-ubuntu24.04` | CUDA only |

---

## Why the Jetson is different, and right

Building PyTorch for a Jetson from source is a day nobody should spend, and the
wheels on `pytorch.org` **do not work on L4T** — NVIDIA publishes its own, matched
to the JetPack. `dustynv/ros` is the community standard because it has already
done that matching.

The L4T tag is read from the device rather than assumed. A container built
against a different `r35.x` than the host driver gets a CUDA context that fails
at *runtime*, not at build time.

```bash
./scripts/lib/platform.sh    # what am I, and why do you think so?
```

---

## When the x86 build stalls

The default base is CUDA only, so two things arrive by download:

| | Size | From |
|---|---|---|
| TensorRT | ~2 GB | NVIDIA's apt repository |
| PyTorch + CUDA wheels | ~3 GB | `download.pytorch.org` |

Neither is a Docker layer. **A dropped connection restarts the whole apt or pip
step**, and on a slow link that is most of the build time. This build has stalled
there twice, for hours each time.

`install_torch.sh` keeps pip's cache so an interrupted wheel *resumes*, and
retries five times with backoff. That helps. It does not make the download small.

### The alternative

```bash
BASE_IMAGE=nvcr.io/nvidia/pytorch:24.12-py3 \
WITH_TENSORRT=0 WITH_TORCH=0 \
  docker compose -f docker/docker-compose.yml build dev
```

`nvcr.io/nvidia/pytorch:24.12-py3` has CUDA, cuDNN, PyTorch **and** TensorRT
already in it, and pulls without an NGC login. Everything big then arrives as
Docker **layers**: CDN-backed, resumable, and cached — a dropped pull continues
from the last layer instead of starting a 3 GB download again.

`WITH_TENSORRT=0 WITH_TORCH=0` because they are already there. Installing them
again would replace a working, NVIDIA-tested pair with one assembled by apt and
pip, which is the combination that goes wrong.

> The NGC image is **larger on disk** — it carries a full training stack. It is
> the right trade when the network is the problem and the disk is not.

---

## What goes in, and why it is not smaller

```
CUDA devel base        ~4.3 GB   nvcc, headers — needed to BUILD, not to run
TensorRT              ~2.0 GB    libnvinfer + the Python bindings
ROS 2 Humble desktop  ~2.5 GB    rviz2 and Qt are most of it
PyTorch + CUDA wheels ~3.0 GB    training and ONNX export
the rest              ~1.0 GB    PlatformIO, micro-ROS agent, Livox SDK
```

**`PROFILE=base` drops rviz2 and Nav2's GUI pieces.** On a vehicle whose entire
job is to run headless, that gigabyte is carried through every image pull, every
deploy and every SD card write for no return.

```bash
PROFILE=base docker compose -f docker/docker-compose.yml build dev
```

---

## Moving between devices

The image is the unit that moves. Nothing needs installing on the target — not
ROS, not CUDA, not PlatformIO.

```bash
# from the machine that built it
docker save ugv:dev | zstd -T0 > ugv-dev.tar.zst
scp ugv-dev.tar.zst ugv@vehicle:

# on the vehicle
zstd -d < ugv-dev.tar.zst | docker load
```

`docker save` over `scp` beats a registry when the vehicle is on a field network
and the registry is not.

> **The RMW must match on both sides.** `docker-compose.yml` passes
> `RMW_IMPLEMENTATION` through from the host, and different DDS implementations
> **do not interoperate** — a node using CycloneDDS and one using FastDDS never
> discover each other, on the same machine, with no error anywhere. Both are
> installed in the image for exactly that reason, and the entrypoint refuses to
> start if the one you asked for is absent.
