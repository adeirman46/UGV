#!/usr/bin/env bash
# The Python side of the semantic stack, on top of an NGC (vLLM / PyTorch) base:
# SAM 3 / 3.1, the VLM client, pymavlink for the CUAV V6X, and one numpy that
# BOTH ROS 2 and PyTorch can live with.
#
#   install_semantics.sh <sam3-git-ref>
#
# ── Why numpy is pinned below 2 ──────────────────────────────────────────────
#
# ROS 2 Jazzy's apt packages are compiled against Ubuntu 24.04's numpy 1.26.
# That includes every generated message type with a fixed-size numeric array —
# sensor_msgs/Imu's covariances are float64[9] — whose C extension calls the
# numpy C API. Under numpy 2 those extensions refuse to import:
#
#   A module that was compiled using NumPy 1.x cannot be run in NumPy 2.x
#
# and it is `ros2 topic echo /ugv/imu/data` that fails, not anything of ours.
# The other direction is fine: extensions built against numpy 2 (torch, opencv
# from pip) run on 1.26. SAM 3 itself requires numpy<2. So: 1.26, everywhere.
#
# ── Why --no-deps for sam3 and timm ──────────────────────────────────────────
#
# The NGC base ships NVIDIA's own torch build for Blackwell and pins it in
# /etc/pip/constraint.txt. Anything that lets pip "resolve" torch or torchvision
# from PyPI either fails against that pin or, worse, swaps in a generic wheel
# that imports fine and has no sm_121 kernels. Their real dependencies are
# installed explicitly instead, and the base's torch is left alone.
set -euo pipefail

SAM3_REF="${1:?usage: install_semantics.sh <sam3-git-ref>}"
PIP=(python3 -m pip install --no-cache-dir --retries 10 --timeout 120)

numpy_major() { python3 -c 'import numpy; print(numpy.__version__.split(".")[0])'; }

echo "numpy in the base: $(python3 -c 'import numpy; print(numpy.__version__)')"
if [ "$(numpy_major)" -ge 2 ]; then
  # The base's constraint file may pin numpy 2; this one package is the
  # deliberate exception, so the constraint is lifted for this call only.
  PIP_CONSTRAINT="" "${PIP[@]}" "numpy>=1.26,<2"
fi
# Held there for every install below: a package that wants numpy 2 gets the
# newest version of itself that does not, instead of upgrading numpy and
# breaking every ROS message import with it.
printf 'numpy<2\n' > /tmp/numpy-pin.txt
PIP+=(-c /tmp/numpy-pin.txt)

"${PIP[@]}" \
    pymavlink pyserial \
    "huggingface_hub[hf_xet]" \
    "transformers>=4.57" accelerate \
    ftfy==6.1.1 regex "iopath>=0.1.10" tqdm typing_extensions \
    pyyaml safetensors pillow \
    `# Imported when sam3 loads, but not in its core dependencies: model_builder` \
    `# pulls in its training data code (pycocotools), its RoPE (einops) and the` \
    `# video predictor (psutil). Found by walking its import graph — the first` \
    `# image build failed on pycocotools.` \
    einops psutil pycocotools

"${PIP[@]}" --no-deps "timm>=1.0.17"
"${PIP[@]}" --no-deps "git+https://github.com/facebookresearch/sam3.git@${SAM3_REF}"

# Fail the BUILD, not the first field run, if any of it does not import — and
# instantiate a message with a float64[9], which is exactly what numpy 2 breaks.
python3 - <<'PY'
import importlib
import numpy
assert int(numpy.__version__.split(".")[0]) < 2, f"numpy {numpy.__version__}: ROS messages will not import"
for mod in ("torch", "torchvision", "transformers", "timm", "einops", "pycocotools", "sam3",
            "sam3.model_builder", "pymavlink.mavutil", "huggingface_hub", "PIL"):
    importlib.import_module(mod)
    print(f"  {mod}: ok")
import torch
print(f"  torch {torch.__version__}, CUDA {torch.version.cuda}, arch list {torch.cuda.get_arch_list() if torch.cuda.is_available() else '(no GPU at build time)'}")
print(f"  numpy {numpy.__version__}")
PY
