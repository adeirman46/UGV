#!/usr/bin/env python3
"""The VLM and SAM 3.1 live on a USB camera, in one plain OpenCV window.

    python3 ugv/tools/semantics/sam3_live.py --device 0                 # VLM labels if its server is up
    python3 ugv/tools/semantics/sam3_live.py --device 0 --no-vlm        # the fixed terrain labels only
    python3 ugv/tools/semantics/sam3_live.py --device 2 --labels person "computer monitor=0.8" floor=0.1

The semantic half of the plan, without ROS: camera -> VLM -> SAM 3.1 -> risk.

  VLM      Cosmos-Reason2 (the vLLM server, ./scripts/run/module/vlm.sh) looks
           at the camera when the scene changes (the same novelty gate as
           vlm_node) and answers a table: each terrain label, its risk 0..1,
           and whether it is the preferred surface.
  SAM 3.1  segments exactly those labels on every frame it can, so the masks
           follow the camera at SAM's rate while the VLM answers every few
           seconds. The backbone runs once per frame; each label adds ~37 ms.

Until the VLM's first answer, or with no server running, SAM uses the fixed
labels from config/semantics.yaml: slower to learn the scene, never blind.
--labels gives your own labels instead and leaves the VLM out.

The camera shows from the first second. While SAM loads, a countdown says how
many seconds are left, timed from this machine's last start.

    label=risk     risk 0..1 (default 0.5). Where two labels overlap, the higher
                   risk wins, the same rule the vehicle's risk image uses.

Keys:  v  ask the VLM now
       r  colour by risk (green -> red) instead of by label
       a  aligned: show the exact frame SAM saw (no lag between video and masks)
       s  save a snapshot to outputs/sam3/
       q / Esc  quit
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
import threading
import time
import urllib.request
from collections import deque

_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO = os.path.abspath(os.path.join(_HERE, "..", "..", ".."))
_TIMES = os.path.join(_REPO, "outputs", "sam3", ".live_load_times.json")
# First-run guesses (s), replaced by what this machine measures.
_DEFAULT_TIMES = {"import": 3.0, "load": 7.0, "warm": 4.0}
# The most labels SAM is given from one VLM answer. Each costs ~37 ms per
# frame; the schema allows more than SAM can afford at a useful rate.
_MAX_VLM_LABELS = 8


# torch FIRST, then Ubuntu's cv2 (the one with a GUI): the other order breaks
# torch's OpenMPI. See gui_cv2.py. torch takes ~1 s, so the window still opens
# almost at once.
import torch  # noqa: E402,F401
sys.path.insert(0, _HERE)
from gui_cv2 import load as _load_cv2  # noqa: E402
cv2 = _load_cv2()
import numpy as np  # noqa: E402

from semantics_common import (camera_name, default_labels, novelty_settings,  # noqa: E402
                              parse_labels)
from ugv_semantics.risk_image import compose_risk, risk_colormap  # noqa: E402

# BGR, far apart on the colour wheel, readable on a camera image.
PALETTE = [(255, 128, 0), (0, 200, 255), (255, 0, 200), (0, 255, 120), (60, 60, 255),
           (255, 255, 0), (180, 120, 255), (0, 140, 255), (200, 255, 120), (255, 180, 180)]
FONT = cv2.FONT_HERSHEY_SIMPLEX
_COLOURS = {}


def colour_of(label):
    """One colour per label for the whole run, so "mud" stays the same colour
    when the VLM's next table lists the labels in another order."""
    if label not in _COLOURS:
        _COLOURS[label] = PALETTE[len(_COLOURS) % len(PALETTE)]
    return _COLOURS[label]


# ── camera ──────────────────────────────────────────────────────────────────

class Camera(threading.Thread):
    """Keeps only the newest frame. A queue of old frames is lag."""

    def __init__(self, device, size=None):
        super().__init__(daemon=True)
        self.device, self.size = device, size
        self.frame, self.stamp, self.seq = None, 0.0, 0
        self.error = ""
        self.times = deque(maxlen=20)
        self.lock = threading.Lock()
        self.running = True
        self.reconnects = 0

    def _open(self):
        dev = int(self.device) if str(self.device).isdigit() else self.device
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            return None
        if self.size:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.size[0])
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.size[1])
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap

    def run(self):
        # A camera that drops off USB (a marginal cable: the kernel logs -71,
        # EPROTO, then re-enumerates it) is reopened, not given up on. Opened
        # through /dev/v4l/by-id/..., which sam3.sh passes, the path follows
        # the camera to whatever /dev/videoN it comes back as.
        lost_since = None
        while self.running:
            cap = self._open()
            if cap is None:
                lost_since = lost_since or time.monotonic()
                self.error = f"camera {self.device}: not there, retrying ({time.monotonic() - lost_since:.0f} s)"
                time.sleep(0.5)
                continue
            self.error, lost_since, fails = "", None, 0
            while self.running:
                ok, frame = cap.read()
                if not ok:
                    fails += 1
                    if fails > 10:
                        break           # gone: release and reopen
                    time.sleep(0.02)
                    continue
                fails = 0
                now = time.monotonic()
                with self.lock:
                    self.frame, self.stamp, self.seq = frame, now, self.seq + 1
                    self.times.append(now)
            cap.release()
            if self.running:
                self.reconnects += 1
                print(f"camera {self.device} lost; reconnecting", flush=True)
                lost_since = time.monotonic()
                self.error = f"camera {self.device}: lost, reconnecting"
                time.sleep(0.5)

    def latest(self):
        with self.lock:
            return self.frame, self.stamp, self.seq

    def fps(self):
        t = self.times
        return (len(t) - 1) / (t[-1] - t[0]) if len(t) > 1 and t[-1] > t[0] else 0.0


def small_rgb(frame, width):
    """BGR camera frame -> RGB at `width` (what SAM and the VLM are given)."""
    h, w = frame.shape[:2]
    if w > width:
        frame = cv2.resize(frame, (width, round(h * width / w)), interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)


# ── SAM ─────────────────────────────────────────────────────────────────────

class SamWorker(threading.Thread):
    """Loads SAM 3.1, then segments the newest camera frame, over and over."""

    def __init__(self, camera, regions, version, width, confidence):
        super().__init__(daemon=True)
        self.camera, self.regions = camera, regions
        self.version, self.width, self.confidence = version, width, confidence
        self.phase, self.phase_started = "import", time.monotonic()
        self.started = self.phase_started
        self.error = ""
        self.result = None          # (frame_bgr, stamp, seq, SegResult, regions)
        self.times = deque(maxlen=10)
        self.measured = {}
        self.lock = threading.Lock()
        self.running = True

    def set_regions(self, regions):
        """New labels (from the VLM); the next pass uses them."""
        with self.lock:
            self.regions = list(regions)

    def _enter(self, phase):
        now = time.monotonic()
        self.measured[self.phase] = now - self.phase_started
        self.phase, self.phase_started = phase, now

    def run(self):
        try:
            from ugv_semantics.sam3_segmenter import Sam3Segmenter   # first: its warning filters
            import sam3.model_builder  # noqa: F401  (a few seconds; timed as its own phase)
            self._enter("load")
            self.seg = Sam3Segmenter(version=self.version, confidence=self.confidence,
                                     log=lambda m: print(m, flush=True))
            self._enter("warm")
            frame = None
            while frame is None and self.running:
                frame, _, _ = self.camera.latest()
                if frame is None:
                    time.sleep(0.05)       # the camera thread keeps retrying
            with self.lock:
                regions = self.regions
            self.seg.segment(small_rgb(frame, self.width), [r.label for r in regions])  # picks kernels; discarded
            self._enter("ready")
            _save_times(self.measured)
            last = -1
            while self.running:
                frame, stamp, seq = self.camera.latest()
                if seq == last:
                    time.sleep(0.005)
                    continue
                last = seq
                with self.lock:
                    regions = self.regions
                res = self.seg.segment(small_rgb(frame, self.width), [r.label for r in regions])
                # The labels travel WITH the masks: the VLM may have changed
                # them while this pass ran.
                self.result = (frame, stamp, seq, res, regions)
                self.times.append(time.monotonic())
        except Exception as e:  # shown in the window, not lost in a terminal
            self.error = f"{type(e).__name__}: {e}"
            print(f"SAM failed: {self.error}", flush=True)

    def hz(self):
        t = self.times
        return (len(t) - 1) / (t[-1] - t[0]) if len(t) > 1 and t[-1] > t[0] else 0.0

    def seconds_left(self):
        est = _load_times()
        order = ["import", "load", "warm"]
        if self.phase not in order:
            return 0.0
        i = order.index(self.phase)
        in_phase = time.monotonic() - self.phase_started
        return max(0.0, est[self.phase] - in_phase) + sum(est[p] for p in order[i + 1:])


def _load_times():
    try:
        with open(_TIMES) as f:
            t = json.load(f)
        return {k: float(t.get(k, v)) for k, v in _DEFAULT_TIMES.items()}
    except (OSError, ValueError):
        return dict(_DEFAULT_TIMES)


def _save_times(measured):
    try:
        os.makedirs(os.path.dirname(_TIMES), exist_ok=True)
        with open(_TIMES, "w") as f:
            json.dump({k: round(v, 2) for k, v in measured.items() if k in _DEFAULT_TIMES}, f)
    except OSError:
        pass


# ── VLM ─────────────────────────────────────────────────────────────────────

class VlmWorker(threading.Thread):
    """Asks the VLM about the camera on scene change, and hands SAM its labels.

    The same loop as vlm_node + risk_segmentation_node on the vehicle: the
    novelty gate decides when a frame is worth a question (scene changed, or
    max_period_s since the last), the answer's labels become SAM's prompts.
    A server that is not up is looked for again every few seconds, so starting
    vlm.sh while this window is open is enough.
    """

    def __init__(self, camera, sam, base_url, context, width):
        super().__init__(daemon=True)
        from ugv_semantics.novelty import NoveltyGate
        from ugv_semantics.vlm_client import OpenAICompatClient
        self.camera, self.sam, self.context, self.width = camera, sam, context, width
        self.client = OpenAICompatClient(base_url=base_url, timeout_s=60.0, image_max_side=width)
        thr, lo, hi = novelty_settings()
        self.gate = NoveltyGate(thr, lo, hi)
        self.state = "connecting"       # connecting | down | waiting | asking | answered | failed
        self.model = ""
        self.assessment = None
        self.answered_at = 0.0
        self.latency = 0.0
        self.asking_since = 0.0
        self.reason = ""
        self.error = ""
        self.force = False
        self.running = True

    def _served(self):
        """The model behind the server, by name; "" when nothing answers."""
        try:
            with urllib.request.urlopen(self.client.base_url + "/models", timeout=3.0) as resp:
                data = json.load(resp).get("data", [])
        except Exception:
            return ""
        if not data:
            return ""
        root = str(data[0].get("root") or data[0].get("id") or "vlm")
        m = re.search(r"models--([^/]+)", root)          # a Hugging Face cache path
        return m.group(1).split("--")[-1] if m else os.path.basename(root.rstrip("/"))

    def run(self):
        next_probe, last_seq = 0.0, -1
        while self.running:
            now = time.monotonic()
            if not self.model:
                if now < next_probe:
                    time.sleep(0.2)
                    continue
                self.model = self._served()
                if not self.model:
                    self.state, next_probe = "down", now + 5.0
                    continue
                print(f"VLM: {self.model} at {self.client.base_url}", flush=True)
                self.state = "waiting"
            frame, _, seq = self.camera.latest()
            if frame is None or seq == last_seq:
                time.sleep(0.05)
                continue
            last_seq = seq
            rgb = small_rgb(frame, self.width)
            ask, reason, _, emb = self.gate.check(rgb, now)
            if self.force:
                ask, reason, self.force = True, "asked (v)", False
            if not ask:
                time.sleep(0.1)
                continue
            self.state, self.reason, self.asking_since = "asking", reason, now
            r = self.client.assess(rgb, self.context)
            # Marked even when it failed: otherwise a broken answer is asked
            # again on the very next frame, forever.
            self.gate.mark(emb, time.monotonic())
            if r.ok and r.assessment.regions:
                a = r.assessment
                self.assessment, self.latency, self.answered_at = a, r.latency_s, time.monotonic()
                self.sam.set_regions(a.regions[:_MAX_VLM_LABELS])
                self.state, self.error = "answered", ""
                print(f"VLM {r.latency_s:.1f} s ({reason}): {a.scene!r}  "
                      + ", ".join(f"{g.label}={g.risk:g}{'*' if g.preferred else ''}"
                                  for g in a.regions[:_MAX_VLM_LABELS]), flush=True)
            else:
                self.error = r.error or "the answer had no regions"
                print(f"VLM failed after {r.latency_s:.1f} s: {self.error}", flush=True)
                if not self._served():
                    self.model, self.state = "", "down"
                else:
                    self.state = "failed"


# ── drawing ─────────────────────────────────────────────────────────────────

def text(img, s, org, scale=0.5, color=(255, 255, 255), thick=1, bg=(0, 0, 0)):
    (tw, th), base = cv2.getTextSize(s, FONT, scale, thick)
    x, y = org
    if bg is not None:
        cv2.rectangle(img, (x - 3, y - th - 4), (x + tw + 3, y + base + 2), bg, -1)
    cv2.putText(img, s, (x, y), FONT, scale, color, thick, cv2.LINE_AA)
    return tw


def fit(s, width, scale=0.5, thick=1):
    """s, cut with '...' to fit `width` pixels. Hershey fonts have no ellipsis glyph."""
    if cv2.getTextSize(s, FONT, scale, thick)[0][0] <= width:
        return s
    while s and cv2.getTextSize(s + "...", FONT, scale, thick)[0][0] > width:
        s = s[:-1]
    return s + "..."


def shade(img, x0, y0, x1, y1, alpha=0.6):
    roi = img[y0:y1, x0:x1]
    roi[:] = (roi * (1 - alpha)).astype(np.uint8)


class Layer:
    """One SAM result turned into what gets drawn, computed once per result."""

    def __init__(self, res, regions, size, by_risk):
        w, h = size
        sh, sw = next(iter(res.masks.values())).shape if res.masks else (h, w)
        risk, _, owner = compose_risk((sh, sw), res.masks, regions)
        owner = cv2.resize(owner, (w, h), interpolation=cv2.INTER_NEAREST)
        self.mask = owner >= 0
        if by_risk:
            risk = cv2.resize(risk, (w, h), interpolation=cv2.INTER_NEAREST)
            self.color = np.ascontiguousarray(risk_colormap(risk)[..., ::-1])
        else:
            lut = np.array([colour_of(r.label) for r in regions] + [(0, 0, 0)], np.uint8)
            self.color = lut[owner]           # owner -1 indexes the last row: black, unused
        self.outlines, self.names = [], []
        for i, reg in enumerate(regions):
            m = (owner == i).astype(np.uint8)
            if not m.any():
                continue
            contours, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            col = colour_of(reg.label)
            self.outlines.append((contours, col))
            big = max(contours, key=cv2.contourArea)
            mo = cv2.moments(big)
            if mo["m00"] > 150:
                self.names.append((f"{reg.label} {reg.risk:.1f}",
                                   (int(mo["m10"] / mo["m00"]), int(mo["m01"] / mo["m00"])), col))

    def draw(self, img):
        if self.mask.any():
            mix = cv2.addWeighted(img, 0.5, self.color, 0.5, 0)
            img[self.mask] = mix[self.mask]
        for contours, col in self.outlines:
            cv2.drawContours(img, contours, -1, col, 2, cv2.LINE_AA)
        for s, (x, y), col in self.names:
            tw = cv2.getTextSize(s, FONT, 0.5, 1)[0][0]
            text(img, s, (x - tw // 2, y), 0.5, (255, 255, 255), 1, bg=(0, 0, 0))


def draw_vlm(img, vlm):
    """Two lines across the top: what the VLM said, and how fresh it is. Returns the height used."""
    if vlm is None:
        return 0
    w, now = img.shape[1], time.monotonic()
    shade(img, 0, 0, w, 46, 0.7)
    a = vlm.assessment
    if vlm.state == "down":
        line1, col = "VLM: no server - SAM is using the fixed labels", (120, 200, 255)
        line2 = "start it in another terminal: ./scripts/run/module/vlm.sh   (picked up here by itself)"
    elif vlm.state == "connecting":
        line1, col, line2 = "VLM: looking for the server ...", (220, 220, 220), ""
    elif a is None:
        col = (220, 220, 220)
        if vlm.state == "asking":
            line1 = f"VLM {vlm.model}: looking at the camera ... {now - vlm.asking_since:.0f} s"
        elif vlm.state == "failed":
            line1, col = f"VLM {vlm.model} failed: {vlm.error}", (80, 80, 255)
        else:
            line1 = f"VLM {vlm.model}: waiting for a frame"
        line2 = "SAM uses the fixed labels until it answers"
    else:
        line1, col = f'VLM {vlm.model}: "{a.scene}"', (255, 255, 255)
        line2 = f"notes: {a.notes}" if a.notes else ""
        if vlm.state == "asking":
            right = f"asking again ({vlm.reason}) {now - vlm.asking_since:.0f} s"
        elif vlm.state == "failed":
            right = f"last ask failed: {vlm.error}"
        else:
            right = f"answered in {vlm.latency:.1f} s, {now - vlm.answered_at:.0f} s ago"
        rw = cv2.getTextSize(right, FONT, 0.45, 1)[0][0]
        cv2.putText(img, right, (w - rw - 8, 19), FONT, 0.45, (200, 200, 200), 1, cv2.LINE_AA)
        line1 = fit(line1, w - rw - 30, 0.5)
    cv2.putText(img, fit(line1, w - 16, 0.5), (8, 19), FONT, 0.5, col, 1, cv2.LINE_AA)
    if line2:
        cv2.putText(img, fit(line2, w - 16, 0.45), (8, 39), FONT, 0.45, (190, 190, 190), 1, cv2.LINE_AA)
    return 46


def draw_legend(img, regions, res, source, y0=0):
    rows = len(regions)
    shade(img, 0, y0, 330, y0 + 28 + 22 * rows)
    cv2.putText(img, source, (10, y0 + 20), FONT, 0.45, (200, 200, 200), 1, cv2.LINE_AA)
    cv2.putText(img, "risk  found", (210, y0 + 20), FONT, 0.45, (200, 200, 200), 1, cv2.LINE_AA)
    for i, reg in enumerate(regions):
        y = y0 + 42 + 22 * i
        n = res.instances.get(reg.label, 0) if res else 0
        found = n > 0
        cv2.rectangle(img, (10, y - 12), (24, y + 2), colour_of(reg.label) if found else (90, 90, 90), -1)
        fg = (255, 255, 255) if found else (140, 140, 140)
        name = fit(reg.label, 165, 0.45) + ("*" if reg.preferred else "")
        cv2.putText(img, name, (32, y), FONT, 0.45, fg, 1, cv2.LINE_AA)
        cv2.putText(img, f"{reg.risk:.2f}", (210, y), FONT, 0.45, fg, 1, cv2.LINE_AA)
        cv2.putText(img, f"x{n}" if res else "-", (265, y), FONT, 0.45, fg, 1, cv2.LINE_AA)


def draw_loading(img, sam, version):
    h, w = img.shape[:2]
    left = sam.seconds_left()
    what = {"import": "importing SAM 3", "load": f"loading {version} weights",
            "warm": "warming up on the first frame"}.get(sam.phase, sam.phase)
    elapsed = time.monotonic() - sam.started
    big = f"Loading SAM {version[3:]}  -  {left:.0f} s left" if left >= 0.5 else \
          f"Loading SAM {version[3:]}  -  almost ready"
    x0, y0, x1, y1 = w // 2 - 260, h // 2 - 60, w // 2 + 260, h // 2 + 60
    shade(img, x0, y0, x1, y1, 0.7)
    tw = cv2.getTextSize(big, FONT, 0.9, 2)[0][0]
    cv2.putText(img, big, (w // 2 - tw // 2, y0 + 40), FONT, 0.9, (255, 255, 255), 2, cv2.LINE_AA)
    frac = min(1.0, elapsed / max(0.1, elapsed + left))
    cv2.rectangle(img, (x0 + 20, y0 + 58), (x1 - 20, y0 + 72), (80, 80, 80), -1)
    cv2.rectangle(img, (x0 + 20, y0 + 58), (x0 + 20 + int((x1 - x0 - 40) * frac), y0 + 72), (0, 200, 0), -1)
    sub = f"{what}  ({elapsed:.0f} s)"
    tw = cv2.getTextSize(sub, FONT, 0.5, 1)[0][0]
    cv2.putText(img, sub, (w // 2 - tw // 2, y0 + 98), FONT, 0.5, (210, 210, 210), 1, cv2.LINE_AA)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--device", default="0", help="camera index or /dev/videoN (default 0)")
    ap.add_argument("--labels", nargs="*", help="your own text prompts, each optionally =risk (no VLM)")
    ap.add_argument("--no-vlm", action="store_true", help="the fixed labels only; do not ask the VLM")
    ap.add_argument("--base-url", default=os.environ.get("UGV_VLM_URL", "http://127.0.0.1:8000/v1"))
    ap.add_argument("--context", default="", help='mission context for the VLM, e.g. "stay on roads"')
    ap.add_argument("--version", default="sam3.1", choices=("sam3.1", "sam3"))
    ap.add_argument("--confidence", type=float, default=0.4)
    ap.add_argument("--width", type=int, default=640, help="frame width SAM and the VLM are given (default 640)")
    ap.add_argument("--view-width", type=int, default=900, help="window width (default 900)")
    ap.add_argument("--size", default="", help="ask the camera for WxH (default: its own)")
    args = ap.parse_args()

    use_vlm = not args.labels and not args.no_vlm
    regions = parse_labels(args.labels) if args.labels else default_labels()
    size = tuple(int(v) for v in args.size.lower().split("x")) if args.size else None
    cam = Camera(args.device, size)
    cam.start()
    sam = SamWorker(cam, regions, args.version, args.width, args.confidence)
    sam.start()
    vlm = VlmWorker(cam, sam, args.base_url, args.context, args.width) if use_vlm else None
    if vlm:
        vlm.start()

    title = f"SAM {args.version[3:]}{' + VLM' if vlm else ''} live - {camera_name(args.device)}"
    cv2.namedWindow(title, cv2.WINDOW_AUTOSIZE | cv2.WINDOW_GUI_NORMAL)
    print(f"{title}: starting with {', '.join(f'{r.label}={r.risk:g}' for r in regions)}", flush=True)
    print(f"keys: {'v ask the VLM now, ' if vlm else ''}r risk colours, a aligned, s snapshot, q/Esc quit",
          flush=True)

    by_risk, aligned = False, False
    layer, layer_key = None, None
    vw = args.view_width
    blank_h = round(vw * 3 / 4)
    shown_once = False
    try:
        while True:
            frame, stamp, _ = cam.latest()
            result = sam.result
            if aligned and result is not None:
                frame, stamp = result[0], result[1]
            if frame is None:
                img = np.zeros((blank_h, vw, 3), np.uint8)
                msg = cam.error or f"opening camera {args.device} ..."
                text(img, msg, (20, blank_h // 2), 0.7, (255, 255, 255), 1, bg=None)
            else:
                h, w = frame.shape[:2]
                vh = round(h * vw / w)
                img = cv2.resize(frame, (vw, vh), interpolation=cv2.INTER_AREA)
                if vlm is None:
                    source = "your labels" if args.labels else "fixed labels"
                else:
                    source = "labels from VLM" if vlm.assessment else "fixed labels"
                if result is not None:
                    key = (result[2], by_risk, vw)
                    if key != layer_key:
                        layer, layer_key = Layer(result[3], result[4], (vw, vh), by_risk), key
                    layer.draw(img)
                    top = draw_vlm(img, vlm)
                    draw_legend(img, result[4], result[3], source, top)
                elif not sam.error:
                    top = draw_vlm(img, vlm)
                    with sam.lock:
                        now_regions = sam.regions
                    draw_legend(img, now_regions, None, source, top)
                    draw_loading(img, sam, args.version)
                else:
                    draw_vlm(img, vlm)
                if cam.error:              # lost: the last frame stays up, frozen, under a banner
                    ih, iw = img.shape[:2]
                    shade(img, 0, ih // 2 - 30, iw, ih // 2 + 30, 0.7)
                    tw = cv2.getTextSize(cam.error, FONT, 0.7, 2)[0][0]
                    cv2.putText(img, cam.error, (iw // 2 - tw // 2, ih // 2 + 8), FONT, 0.7,
                                (80, 80, 255), 2, cv2.LINE_AA)

            # status bar
            h = img.shape[0]
            shade(img, 0, h - 26, img.shape[1], h, 0.65)
            if sam.error:
                status = f"SAM failed: {sam.error}"[:120]
                col = (80, 80, 255)
            elif result is not None:
                res = result[3]
                age = time.monotonic() - result[1]
                status = (f"SAM {args.version[3:]} {sam.hz():.1f} Hz  (backbone {res.backbone_ms:.0f} ms"
                          f" + {len(result[4])} labels {res.prompts_ms:.0f} ms)   camera {cam.fps():.1f} fps"
                          f"   masks {age:.1f} s old{'  [aligned]' if aligned else ''}"
                          f"{f'   USB drops {cam.reconnects}' if cam.reconnects else ''}")
                col = (255, 255, 255)
            else:
                status = f"camera {cam.fps():.1f} fps   SAM: {sam.phase}"
                col = (220, 220, 220)
            cv2.putText(img, status, (8, h - 8), FONT, 0.45, col, 1, cv2.LINE_AA)
            hint = ("v ask  " if vlm else "") + "r risk  a aligned  s save  q quit"
            tw = cv2.getTextSize(hint, FONT, 0.4, 1)[0][0]
            if img.shape[1] - tw - 10 > cv2.getTextSize(status, FONT, 0.45, 1)[0][0] + 20:
                cv2.putText(img, hint, (img.shape[1] - tw - 8, h - 8), FONT, 0.4, (170, 170, 170), 1, cv2.LINE_AA)

            cv2.imshow(title, img)
            shown_once = True
            k = cv2.waitKey(15) & 0xFF
            if k in (ord("q"), 27):
                break
            if k == ord("r"):
                by_risk = not by_risk
            elif k == ord("a"):
                aligned = not aligned
            elif k == ord("v") and vlm is not None:
                vlm.force = True
            elif k == ord("s"):
                out = os.path.join(_REPO, "outputs", "sam3", time.strftime("live_%Y%m%d_%H%M%S.png"))
                os.makedirs(os.path.dirname(out), exist_ok=True)
                cv2.imwrite(out, img)
                print(f"saved {os.path.relpath(out, _REPO)}", flush=True)
            if shown_once and cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                break       # closed with the window's X
    except KeyboardInterrupt:
        pass
    finally:
        threads = [t for t in (cam, sam, vlm) if t is not None]
        for t in threads:
            t.running = False
        cv2.destroyAllWindows()
        # Let the threads leave C++ (a camera read: <= 1 frame; a SAM pass:
        # ~0.4 s) before the interpreter goes away. Exiting with them still
        # inside OpenCV/CUDA aborted ("terminate called without an active
        # exception", exit 134) when the window was closed. The VLM thread may
        # be waiting on an HTTP answer; it holds nothing native, so it is not
        # waited for.
        for t in (cam, sam):
            t.join(timeout=3.0)
        sys.stdout.flush()
        if cam.is_alive() or sam.is_alive() or (vlm is not None and vlm.is_alive()):
            os._exit(0)         # still stuck in a driver call or a request: skip C++ teardown
    return 0


if __name__ == "__main__":
    sys.exit(main())
