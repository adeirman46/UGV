#!/usr/bin/env bash
# PyTorch, matched to the CUDA in this image.
#
#   install_torch.sh <cuda-short>     e.g. cu126, cu121, or "cpu"
#
# Separate from the Dockerfile because the wheel index is the one thing that
# differs per target and gets copy-pasted wrong: a cu121 wheel on a CUDA 12.6
# image imports fine and fails at the first kernel launch, and a cu126 wheel on
# the Jetson does not exist at all (aarch64 Jetson wheels come from NVIDIA, not
# from pytorch.org).
#
# Torch is here for training, for prototyping, and on the DGX for SAM 3.1 and
# the terrain map, which the GB10 runs in PyTorch with room to spare. On a
# Xavier-class Jetson, a PyTorch model in the control loop is roughly an order of
# magnitude slower than the same network as a TensorRT engine, and on a machine
# budgeted at 3 of 6 cores that is the difference between fitting and not.
set -euo pipefail

VARIANT="${1:-cu126}"

pip3 install --no-cache-dir --upgrade pip

# ── Downloading 3 GB over a real connection ─────────────────────────────────
#
# The torch wheel alone is ~850 MB and this step regularly runs for half an
# hour. On a connection that drops a DNS lookup once in that window, the build
# fails at 548/844 MB and takes the whole image with it — which is what happened
# here, with pip's own verdict: "This is an issue with network connectivity, not
# pip."
#
# So: no --no-cache-dir. pip's cache is what lets an interrupted download RESUME
# instead of restarting, and a retry that begins again from zero on a flaky link
# never finishes. The cache is removed at the end instead, which costs one layer
# of image size and buys a build that survives its network.
PIP_FLAGS=(--retries 10 --timeout 120)

# Outer retries on top of pip's own, because pip retries the REQUEST while this
# retries the whole resolve-and-download — the failure above exhausted the inner
# retries and needed the outer one.
torch_install() {
    local attempt
    for attempt in 1 2 3 4 5; do
        if "$@"; then
            return 0
        fi
        echo "torch: attempt ${attempt} failed; waiting $((attempt * 20))s" >&2
        sleep $((attempt * 20))
    done
    echo >&2
    echo "torch: gave up after 5 attempts." >&2
    echo "  This is almost always the network, not the image." >&2
    echo "  The rest of the image is fine — build without it and add it later:" >&2
    echo "      docker compose build --build-arg WITH_TORCH=0 dev" >&2
    echo "      ./scripts/ugv.sh pip install torch --index-url \\" >&2
    echo "          https://download.pytorch.org/whl/${VARIANT}" >&2
    echo "  Inference on the vehicle uses TensorRT and does NOT need torch." >&2
    return 1
}

case "${VARIANT}" in
  cpu)
    torch_install pip3 install "${PIP_FLAGS[@]}" torch torchvision \
      --index-url https://download.pytorch.org/whl/cpu
    ;;
  jetson)
    # NVIDIA publishes Jetson wheels on their own index; the version must match
    # the JetPack. Nothing is installed here rather than installing a wheel that
    # will not import — see the Jetson section of docker/README.md.
    echo "Jetson: install the NVIDIA-published wheel that matches your JetPack."
    echo "  https://developer.download.nvidia.com/compute/redist/jp/"
    exit 0
    ;;
  *)
    torch_install pip3 install "${PIP_FLAGS[@]}" torch torchvision \
      --index-url "https://download.pytorch.org/whl/${VARIANT}"
    ;;
esac

# The cache existed so a dropped connection could resume. It has done its job.
rm -rf /root/.cache/pip

python3 -c "import torch; print('torch', torch.__version__, 'cuda', torch.version.cuda)"
