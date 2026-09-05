#!/usr/bin/env bash
# The Python side of inference: TensorRT bindings, onnxruntime, and the tools to
# export a model.
#
#   install_inference.sh [gpu|cpu]
#
# The image already carries libnvinfer through the TensorRT apt packages, but the
# PYTHON BINDINGS are a separate package — and without them a node that imports
# `tensorrt` fails, while `ls /usr/lib/.../libnvinfer.so` says TensorRT is
# installed. That gap cost an hour once.
set -euo pipefail

VARIANT="${1:-gpu}"

pip3 install --no-cache-dir --upgrade pip

# ── sympy, and why it needs saying ──────────────────────────────────────────
#
# Ubuntu ships sympy 1.9 through apt, installed the old distutils way. torch —
# pulled in below by ultralytics — needs a newer one, and pip REFUSES to replace
# a distutils package:
#
#   error: uninstall-distutils-installed-package
#   Cannot uninstall sympy 1.9 ... we cannot accurately determine which files
#   belong to it which would lead to only a partial uninstall.
#
# That is pip being careful, not pip being broken. `--ignore-installed` puts the
# new one in site-packages ahead of the old on sys.path and leaves the apt files
# alone, which is what every ROS image ends up doing.
#
# Done HERE, before anything that depends on it, so the failure cannot come back
# in the middle of a 3 GB torch install.
pip3 install --no-cache-dir --ignore-installed sympy

# ── scipy, for the same reason one version further on ───────────────────────
# The base image pairs scipy 1.8.0 with numpy 2.2. scipy 1.8 predates numpy 2
# and still imports `np.Inf`, which numpy 2 removed, so ANY import of scipy
# fails:
#
#   ImportError: cannot import name 'Inf' from 'numpy'
#
# That is what killed the SegFormer export — not the model, not CUDA, a
# five-year version gap between two packages in the same image. 1.13 is the
# first release that supports numpy 2.
# Pillow too, and for the same reason. The base image's apt Pillow predates
# 9.1, which is where PIL.Image.Resampling arrived; transformers reaches for it
# at import time and dies with
#
#   AttributeError: module 'PIL.Image' has no attribute 'Resampling'
#
# reported, unhelpfully, as "Could not import module
# 'SegformerForSemanticSegmentation'. Are this object's requirements defined
# correctly?" — which sends you looking at the model, not at Pillow.
pip3 install --no-cache-dir --upgrade "scipy>=1.13" "pillow>=9.1"

# onnxscript. torch 2.13's ONNX exporter imports it lazily, so a build without
# it looks fine until the moment you actually export a model, and then reports
#   ModuleNotFoundError: No module named 'onnxscript'
# from four frames inside torch.onnx.
pip3 install --no-cache-dir onnxscript

# packaging, for the fourth time in the same shape. The base image pairs apt's
# packaging 21.3 (2021) with setuptools 84 (2025); setuptools calls
# canonicalize_version(..., strip_trailing_zero=...) which 21.3 has never heard
# of, and EVERY ament_cmake_python package fails to build:
#
#   TypeError: canonicalize_version() got an unexpected keyword argument
#
# Nothing in the error names setuptools or packaging, so it reads as a broken
# message package.
pip3 install --no-cache-dir --upgrade "packaging>=24.2"

# ── Exporting a model ───────────────────────────────────────────────────────
# transformers + onnx to turn a HuggingFace checkpoint into ONNX; trtexec (from
# the TensorRT apt package) turns that into an engine on the machine that will
# run it. Engines are NOT portable across GPU architecture or TensorRT version,
# so the conversion has to happen here rather than being shipped.
# The EXPORT toolchain. torch comes from install_torch.sh, which runs after
# this and brings the CUDA build; these are the layers on top of it that turn a
# checkpoint into ONNX.
pip3 install --no-cache-dir \
    "transformers>=4.40" \
    "onnx>=1.15" \
    "onnxsim" \
    "huggingface_hub" \
    "ultralytics"

case "${VARIANT}" in
  gpu)
    # onnxruntime-gpu is the fallback when no engine has been built yet, and the
    # only backend at all on a machine with CUDA but no TensorRT.
    pip3 install --no-cache-dir onnxruntime-gpu || \
      pip3 install --no-cache-dir onnxruntime
    # The TensorRT Python bindings. `python3-libnvinfer` is the apt name; the pip
    # `tensorrt` wheel pulls its own CUDA and conflicts with the system one.
    apt-get update
    apt-get install -y --no-install-recommends python3-libnvinfer || \
      echo "python3-libnvinfer unavailable — onnxruntime will be the backend"
    rm -rf /var/lib/apt/lists/*
    # pycuda: TensorRT's Python API needs an explicit CUDA context and buffers.
    pip3 install --no-cache-dir pycuda || \
      echo "pycuda unavailable — the TensorRT backend will not load"
    ;;
  cpu)
    pip3 install --no-cache-dir onnxruntime
    ;;
  *)
    echo "unknown variant: ${VARIANT}" >&2; exit 1 ;;
esac

python3 - <<'PY'
mods = ("tensorrt", "pycuda", "onnxruntime", "transformers",
        "onnx", "ultralytics")
for m in mods:
    try:
        __import__(m)
        print(f"  {m}: ok")
    except Exception as exc:
        print(f"  {m}: NOT AVAILABLE ({type(exc).__name__})")
PY
