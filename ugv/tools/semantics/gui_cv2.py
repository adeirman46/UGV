"""An OpenCV that can open a window, inside the DGX container.

    from gui_cv2 import load
    cv2 = load()

The container's pip OpenCV (NVIDIA's) is built headless: cv2.imshow fails.
Ubuntu's python3-opencv has a GUI (Qt5). This loads ONLY that cv2 module, by
file, and registers it as `cv2` so anything imported later gets the same one.
Putting all of /usr/lib/python3/dist-packages first on sys.path would also swap
in Ubuntu's older numpy and other packages underneath torch.

If torch is used in the same process, import torch FIRST. Ubuntu's cv2 links
Ubuntu's OpenMPI (through VTK and HDF5). Loaded first, it takes the
libmpi.so.40 name, and torch, built against NVIDIA's newer HPC-X OpenMPI, then
fails with "undefined symbol: ompi_mpi_short_float". In the other order, cv2
uses HPC-X's library and both work.
"""

from __future__ import annotations

import glob
import importlib.util
import os
import sys


def _runtime_dir() -> None:
    """Qt wants XDG_RUNTIME_DIR, which a container has no login session to set.

    Without it Qt picks /tmp/runtime-<user> itself and says so on every start
    ("QStandardPaths: XDG_RUNTIME_DIR not set"), which reads like an error.
    Make the same directory, private as Qt requires (0700), and say nothing.
    """
    if os.environ.get("XDG_RUNTIME_DIR"):
        return
    path = f"/tmp/runtime-{os.getuid()}"
    try:
        os.makedirs(path, mode=0o700, exist_ok=True)
        os.chmod(path, 0o700)
        os.environ["XDG_RUNTIME_DIR"] = path
    except OSError:
        pass        # Qt falls back on its own, with its one-line notice


def load():
    if "cv2" in sys.modules:
        return sys.modules["cv2"]
    _runtime_dir()
    for path in sorted(glob.glob("/usr/lib/python3/dist-packages/cv2*.so")):
        spec = importlib.util.spec_from_file_location("cv2", path)
        mod = importlib.util.module_from_spec(spec)
        sys.modules["cv2"] = mod
        spec.loader.exec_module(mod)
        return mod
    import cv2  # a desktop machine with a normal OpenCV
    return cv2
