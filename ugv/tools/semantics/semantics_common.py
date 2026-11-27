"""What the SAM 3.1 and VLM test tools share: the labels and one camera frame.

No torch and no GUI here, so importing it costs nothing and fixes no import
order (see gui_cv2.py for the order that matters).
"""

from __future__ import annotations

import os
import sys
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(_HERE, "..", "..", ".."))
PKG = os.path.join(_HERE, "..", "..", "src", "high_level", "perception", "ugv_semantics")
SAMPLE = os.path.join(_HERE, "samples", "alpine_trail.jpg")
if PKG not in sys.path:
    sys.path.insert(0, PKG)

from ugv_semantics.terrain_schema import Region  # noqa: E402


def _config():
    import yaml
    with open(os.path.join(PKG, "config", "semantics.yaml")) as f:
        return yaml.safe_load(f)


def default_labels():
    """The fixed terrain labels the vehicle uses until the VLM answers."""
    p = _config()["risk_segmentation_node"]["ros__parameters"]
    return [Region(l, float(r), bool(pr)) for l, r, pr in
            zip(p["fixed_labels"], p["fixed_risks"], p["fixed_preferred"])]


def novelty_settings():
    """vlm_node's scene-change gate, so the tools ask the VLM as often as the vehicle does."""
    p = _config()["vlm_node"]["ros__parameters"]
    return (float(p.get("novelty_threshold", 0.12)), float(p.get("min_period_s", 1.0)),
            float(p.get("max_period_s", 15.0)))


def parse_labels(items):
    """["person", "floor=0.1"] -> Regions. Risk 0.5 when not given; <= 0.2 is preferred."""
    regions = []
    for item in items:
        name, _, risk = item.partition("=")
        r = float(risk) if risk else 0.5
        regions.append(Region(name.strip(), r, r <= 0.2))
    return regions


def camera_name(device) -> str:
    """/dev/v4l/by-id/usb-Arducam_Arducam_B0627__USB3_3.2MP_-video-index0 -> 'Arducam Arducam B0627 USB3 3.2MP'."""
    name = f"/dev/video{device}" if str(device).isdigit() else str(device)
    if "/by-id/" in name:
        name = os.path.basename(name).removeprefix("usb-").split("-video-index")[0]
        name = " ".join(name.replace("_", " ").split())
    return name


def grab_frame(device, settle_s: float = 1.5):
    """One RGB frame from a V4L2 camera, after auto-exposure has settled.

    The first frames of a UVC camera are dark or washed out while its exposure
    loop converges; at the IMX900's 5 fps over USB 2.0 that is the first
    second or so. Raises RuntimeError with the reason when there is no frame:
    the most common one is another program (the live window) holding it.
    """
    import cv2
    dev = int(device) if str(device).isdigit() else device
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise RuntimeError(f"cannot open {device} (unplugged, or another program has it: "
                           "only one can stream a camera at a time)")
    try:
        frame, t0 = None, time.monotonic()
        while time.monotonic() - t0 < settle_s or frame is None:
            ok, f = cap.read()
            if ok:
                frame = f
            elif time.monotonic() - t0 > settle_s + 5.0:
                raise RuntimeError(f"{device} opened but sends no frames")
    finally:
        cap.release()
    return cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)


def save_rgb(rgb, path: str) -> str:
    """Write an RGB frame (what was sent to the model) and return it relative to the repo."""
    from PIL import Image
    os.makedirs(os.path.dirname(path), exist_ok=True)
    Image.fromarray(rgb).save(path, quality=92)
    return shown(path)


def shown(path: str) -> str:
    """A path as the user can open it: relative to the repo, which the container
    mounts at /workspace and the host has at ~/UGV, so it is right in both."""
    path = os.path.abspath(path)
    return os.path.relpath(path, REPO) if path.startswith(REPO + os.sep) else path
