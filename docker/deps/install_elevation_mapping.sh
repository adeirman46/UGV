#!/usr/bin/env bash
# elevation_mapping_cupy's Python side (Stage D of the plan): CuPy for CUDA 13,
# and the four pure-Python libraries the map imports.
#
#   cupy-cuda13x 13.6.0   the FIRST CuPy with CUDA 13 wheels, and the last that
#                         accepts numpy < 2. 14.x requires numpy >= 2, which this
#                         image cannot take: ROS Jazzy's Python bindings are
#                         built against numpy 1.x (see install_semantics.sh).
#                         Kernels are compiled at run time by NVRTC, which knows
#                         the GB10 (sm_121).
#   simple-parsing        elevation_mapping_cupy.parameter
#   ruamel.yaml           its plugin manager
#   shapely               its traversability polygons
#   scipy 1.16            the base ships SciPy 1.18, which needs numpy >= 2 and
#                         so fails to import here at all ("numpy has no
#                         attribute long") — and cupyx imports it. 1.16 is the
#                         newest that takes numpy 1.x.
#
# torch (its traversability filter) is already in the base. sklearn (the
# features_pca plugin) and chainer are NOT installed: neither is enabled.
#
# /tmp/wheels may hold the CuPy and SciPy wheels already (66 + 33 MB): pip fetches each
# over one connection — minutes on the vehicle's 4G link, and a drop restarts
# it. scripts/setup/assets/vendor_elevation_mapping.sh fetches it in parallel
# ranges into docker/wheels/, which the Dockerfile copies here. Without it, pip
# downloads it.
set -euo pipefail

PIP=(python3 -m pip install --no-cache-dir --retries 10 --timeout 120)
printf 'numpy<2\n' > /tmp/numpy-pin.txt

"${PIP[@]}" -c /tmp/numpy-pin.txt --find-links /tmp/wheels \
    "cupy-cuda13x==13.6.0" "fastrlock>=0.5" "scipy>=1.11,<1.17" \
    simple-parsing "ruamel.yaml" shapely

# No GPU at build time, so no kernel runs here — the import is the check.
python3 - <<'PY'
import numpy, scipy.sparse, cupy, cupyx.scipy.ndimage, simple_parsing, ruamel.yaml, shapely
assert int(numpy.__version__.split(".")[0]) < 2, f"numpy {numpy.__version__}: ROS messages will not import"
import scipy
print(f"  cupy {cupy.__version__}, scipy {scipy.__version__}, numpy {numpy.__version__}: ok")
PY
