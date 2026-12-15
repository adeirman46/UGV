#!/usr/bin/env python3
"""What the perception sees, in one window: the camera with the segmentation and the planned path, the path
planning in numbers and from above, the layers behind it, and the VLM's latest exchange.

    python3 ugv/tools/semantics/semantics_view.py          (autonomy.sh / windows.sh open it, with a display)

    in  /ugv/vision/overlay/compressed      vision_path_node: the camera, drivable road, corridor / path, LiDAR
                                            obstacles, GPS waypoint arrow (shown when fresh, else the next one)
        /ugv/semantics/overlay/compressed   risk_segmentation_node: each region tinted by its risk (SAN / SAM)
        /ugv/vision/status                  vision_path_node: planner, length, why it ends, camera, LiDAR, ...
        /ugv/vision/bev/compressed          vision_path_node: the path planning from above
        /ugv/vision/drivable/compressed     vision_path_node: P(drivable) in this frame
        /ugv/vision/cost/compressed         vision_path_node: the cost the image path went through, and the path
        /ugv/semantics/regions              risk_segmentation_node: the labels as used (risk, preferred, LiDAR
                                            heights: a roof above the vehicle is "overhead 2.6 m", grey)
        /ugv/semantics/vlm_debug            vlm_node: {system, user, answer, scene, notes, regions, latency_s, ...}

2026-12-14: set in proper type (Open Sans) on a quiet dark layout; the text that used to be burnt into the
camera picture (vision_path_node overlay_text: false) is drawn here. q or Esc closes the window.
"""
from __future__ import annotations

import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gui_cv2 import load  # noqa: E402  (Ubuntu's cv2 by file: it has a GUI)

cv2 = load()
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import CompressedImage  # noqa: E402
from std_msgs.msg import String  # noqa: E402

W, H = 1920, 1100                     # the canvas; the window scales it
M = 24                                # outer margin
GAP = 16
LEFT_W = 1088                         # the camera panel
RIGHT_X = M + LEFT_W + GAP + 8
RIGHT_W = W - RIGHT_X - M

# colours (RGB): a quiet dark theme
BG = (13, 17, 23)
PANEL = (22, 27, 34)
PANEL2 = (28, 34, 43)
BORDER = (48, 54, 61)
TEXT = (230, 237, 243)
TEXT2 = (150, 160, 172)
MUTED = (110, 118, 129)
ACCENT = (88, 166, 255)
OK = (63, 185, 80)
WARN = (210, 153, 34)
ERR = (248, 81, 73)
# the picture's own colours, for the legend (RGB of vision_path_node's BGR)
LEGEND = [("drivable road", (170, 235, 80), "fill"), ("corridor taken", (0, 230, 255), "fill"),
          ("GPS waypoint", (40, 160, 255), "arrow"), ("image path (narrow road)", (235, 30, 30), "line"),
          ("LiDAR obstacle", (255, 140, 0), "dot"), ("LiDAR way out", (255, 60, 255), "line"),
          ("ends early", (255, 220, 0), "line"), ("level ground", (200, 200, 200), "dot"),
          ("higher", (120, 200, 90), "dot"), ("lower", (70, 160, 230), "dot"), ("too steep", (170, 95, 40), "dot")]

FONT_DIRS = ["/usr/share/fonts/truetype/open-sans", "/usr/share/fonts/truetype/dejavu",
             "/usr/share/fonts/truetype/ubuntu"]


def _font(names, size):
    for d in FONT_DIRS:
        for n in names:
            p = os.path.join(d, n)
            if os.path.exists(p):
                return ImageFont.truetype(p, size)
    return ImageFont.load_default()


REG = ["OpenSans-Regular.ttf", "OpenSans.ttf", "DejaVuSans.ttf", "Ubuntu-R.ttf"]
SEMI = ["OpenSans-Semibold.ttf", "OpenSans-SemiBold.ttf", "OpenSans-Bold.ttf", "DejaVuSans-Bold.ttf"]
BOLD = ["OpenSans-Bold.ttf", "DejaVuSans-Bold.ttf"]
MONO = ["DejaVuSansMono.ttf", "NotoSansMono-Regular.ttf"]
F = {"title": _font(BOLD, 22), "sub": _font(REG, 13), "h": _font(SEMI, 16), "big": _font(BOLD, 30),
     "body": _font(REG, 15), "body_s": _font(REG, 13), "small": _font(REG, 12), "label": _font(SEMI, 12),
     "mono": _font(MONO, 11), "pill": _font(SEMI, 12), "chip": _font(SEMI, 13), "banner": _font(SEMI, 15)}


def risk_colour(r: float):
    """0 green .. 0.5 amber .. 1 red (RGB)."""
    r = max(0.0, min(1.0, r))
    if r <= 0.5:
        a = r / 0.5
        return tuple(int(OK[i] * (1 - a) + WARN[i] * a) for i in range(3))
    a = (r - 0.5) / 0.5
    return tuple(int(WARN[i] * (1 - a) + ERR[i] * a) for i in range(3))


def wrap(text: str, font, width_px: int):
    lines = []
    for para in (text or "").splitlines() or [""]:
        cur = ""
        for w in para.split():
            cand = (cur + " " + w).strip()
            if font.getlength(cand) <= width_px:
                cur = cand
            else:
                if cur:
                    lines.append(cur)
                while font.getlength(w) > width_px and len(w) > 4:      # one very long token (JSON)
                    k = max(1, int(len(w) * width_px / font.getlength(w)) - 1)
                    lines.append(w[:k])
                    w = w[k:]
                cur = w
        lines.append(cur)
    return lines


def _decode(msg):
    return cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)


class View:
    def __init__(self) -> None:
        self.img = None                  # the segmentation overlay (SAN / SAM)
        self.img_t = 0.0
        self.times = []
        self.vimg = None                 # the camera with the path (vision_path_node)
        self.vimg_t = 0.0
        self.vtimes = []
        self.bev, self.bev_t = None, 0.0
        self.drive, self.drive_t = None, 0.0
        self.cost, self.cost_t = None, 0.0
        self.status, self.status_t = {}, 0.0
        self.used, self.used_t = None, 0.0
        self.legend = None               # every label SAN gave: [{"label", "rgb", "share"}]
        self.labels, self.labels_t = None, 0.0
        self.vlm, self.vlm_t = None, 0.0

    # ── inputs ──────────────────────────────────────────────────────────────
    def on_overlay(self, msg) -> None:
        img = _decode(msg)
        if img is not None:
            self.img, self.img_t = img, time.monotonic()
            self.times = (self.times + [self.img_t])[-20:]

    def on_vision_overlay(self, msg) -> None:
        img = _decode(msg)
        if img is not None:
            self.vimg, self.vimg_t = img, time.monotonic()
            self.vtimes = (self.vtimes + [self.vimg_t])[-20:]

    def on_bev(self, msg) -> None:
        img = _decode(msg)
        if img is not None:
            self.bev, self.bev_t = img, time.monotonic()

    def on_drive(self, msg) -> None:
        img = _decode(msg)
        if img is not None:
            self.drive, self.drive_t = img, time.monotonic()

    def on_cost(self, msg) -> None:
        img = _decode(msg)
        if img is not None:
            self.cost, self.cost_t = img, time.monotonic()

    def on_status(self, msg) -> None:
        try:
            self.status, self.status_t = json.loads(msg.data), time.monotonic()
        except ValueError:
            pass

    def on_regions(self, msg) -> None:
        try:
            d = json.loads(msg.data)
            self.used, self.used_t, self.legend = d.get("regions"), time.monotonic(), d.get("labels")
        except (ValueError, AttributeError):
            pass

    def on_labels(self, msg) -> None:
        img = _decode(msg)
        if img is not None:
            self.labels, self.labels_t = img, time.monotonic()

    def on_vlm(self, msg) -> None:
        try:
            self.vlm, self.vlm_t = json.loads(msg.data), time.time()
        except ValueError:
            pass

    # ── drawing helpers ───────────────────────────────────────────────────────
    @staticmethod
    def _hz(times):
        return (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 and times[-1] > times[0] else 0.0

    @staticmethod
    def _paste(canvas: Image.Image, bgr, box, fill_colour=PANEL2):
        """bgr fitted into box (x, y, w, h), centred, aspect kept; returns the image's (x, y, w, h)."""
        x, y, w, h = box
        if bgr is None:
            return None
        ih, iw = bgr.shape[:2]
        s = min(w / iw, h / ih)
        nw, nh = max(1, int(iw * s)), max(1, int(ih * s))
        im = Image.fromarray(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)).resize(
            (nw, nh), Image.BILINEAR if s > 1 else Image.LANCZOS)
        ox, oy = x + (w - nw) // 2, y + (h - nh) // 2
        canvas.paste(im, (ox, oy))
        return ox, oy, nw, nh

    @staticmethod
    def _panel(d: ImageDraw.ImageDraw, box, title=None, colour=PANEL):
        x, y, w, h = box
        d.rounded_rectangle((x, y, x + w, y + h), radius=10, fill=colour, outline=BORDER, width=1)
        if title:
            d.text((x + 16, y + 12), title, font=F["h"], fill=TEXT)

    @staticmethod
    def _pill(d, x_right, y, label, value, colour):
        """A status pill ending at x_right; returns its left x."""
        text = f"{label}  {value}"
        tw = F["pill"].getlength(text)
        x0 = int(x_right - tw - 34)
        d.rounded_rectangle((x0, y, x_right, y + 30), radius=15, fill=PANEL, outline=BORDER)
        d.ellipse((x0 + 12, y + 11, x0 + 20, y + 19), fill=colour)
        d.text((x0 + 26, y + 7), label, font=F["pill"], fill=TEXT2)
        d.text((x0 + 26 + F["pill"].getlength(label + "  "), y + 7), value, font=F["pill"], fill=TEXT)
        return x0

    @staticmethod
    def _kv(d, x, y, key, value, colour=TEXT, kw=130):
        d.text((x, y), key, font=F["small"], fill=TEXT2)
        d.text((x + kw, y - 1), value, font=F["body_s"], fill=colour)
        return y + 22

    def _block(self, d, x, y, w, y_max, title, body, font, colour, max_lines=None):
        """A titled, wrapped paragraph; returns the y after it (never past y_max)."""
        if y > y_max - 24:
            return y
        d.text((x, y), title.upper(), font=F["label"], fill=ACCENT)
        y += 20
        lines = wrap(body or "-", font, w)
        lh = int(font.size * 1.35)
        if max_lines and len(lines) > max_lines:
            lines = lines[:max_lines - 1] + ["…"]
        for ln in lines:
            if y + lh > y_max:
                d.text((x, y), "…", font=font, fill=MUTED)
                return y_max
            d.text((x, y), ln, font=font, fill=colour)
            y += lh
        return y + 10

    # ── the window ────────────────────────────────────────────────────────────
    def draw(self) -> np.ndarray:
        now = time.monotonic()
        canvas = Image.new("RGB", (W, H), BG)
        d = ImageDraw.Draw(canvas)
        st = self.status if now - self.status_t < 3.0 else {}
        v = self.vlm or {}

        # header: title and the health of every input
        d.text((M, 14), "UGV Perception", font=F["title"], fill=TEXT)
        d.text((M + F["title"].getlength("UGV Perception") + 14, 22), "segmentation  ·  vision path  ·  VLM",
               font=F["sub"], fill=TEXT2)
        cam = st.get("camera") or {}
        cam_age = cam.get("age_s")
        seg_hz = self._hz(self.times)
        seg_age = now - self.img_t if self.img_t else None
        lidar_age = st.get("lidar_age_s")
        x = W - M
        vlm_age = time.time() - float(v.get("t", 0)) if v else None
        x = self._pill(d, x, 13, "VLM", (f"{'OK' if v.get('ok') else 'FAILED'} · {v.get('latency_s', 0):.1f} s"
                                         if v else "no answer"),
                       (OK if v.get("ok") else ERR) if v else WARN) - 8
        x = self._pill(d, x, 13, "Segmentation", f"{seg_hz:.1f} Hz" if seg_age is not None and seg_age < 3
                       else "stalled", OK if seg_age is not None and seg_age < 3 else ERR) - 8
        x = self._pill(d, x, 13, "Camera", (f"{cam.get('fps', 0):.0f} fps" if cam_age is not None and cam_age < 2
                                            else "no frame"),
                       OK if cam_age is not None and cam_age < 2 else ERR) - 8
        if "lidar_age_s" in st:          # an older vision node has no lidar_age_s: a dict under "lidar" = in use
            lid_ok = lidar_age is not None and lidar_age < 1.0
        else:
            lid_ok = isinstance(st.get("lidar"), dict) or not st
        x = self._pill(d, x, 13, "LiDAR", "live" if lid_ok else ("no odometry" if st.get("lidar_arriving") else "none"),
                       OK if lid_ok else ERR) - 8
        g = st.get("goal_deg")
        self._pill(d, x, 13, "GPS waypoint", (f"{abs(g):.0f}° {'left' if g > 0 else 'right'}" if g is not None
                                              else "no route"), ACCENT if g is not None else MUTED)

        # left: the camera
        top = 60
        cam_h = int(LEFT_W * 0.75)
        self._panel(d, (M, top, LEFT_W, cam_h + 46))
        fresh_v = self.vimg is not None and now - self.vimg_t < 3.0
        shown = self.vimg if fresh_v else self.img
        placed = self._paste(canvas, shown, (M + 1, top + 1, LEFT_W - 2, cam_h))
        if placed is None:
            msg = "Waiting for the camera overlay (vision_path_node / risk_segmentation_node) …"
            d.text((M + (LEFT_W - F["body"].getlength(msg)) / 2, top + cam_h / 2), msg, font=F["body"], fill=TEXT2)
        # alerts, over the top of the picture
        alerts = []
        if cam_age is None or cam_age > 2.0:
            if st:
                alerts.append((ERR, "Camera: " + (f"no frame for {cam_age:.0f} s" if cam_age is not None else "no frame")
                               + "  —  check the USB cable / port. The vehicle uses the LiDAR's way out only."))
        if st and not lid_ok:
            alerts.append((ERR, "LiDAR: scans arrive but cannot be placed — no odometry (V6X IMU? QGroundControl "
                                "holding its port?)" if st.get("lidar_arriving")
                           else "LiDAR: no scan — no obstacle check (restart.sh says why)"))
        if v and not v.get("ok") and v.get("error"):
            alerts.append((WARN, f"VLM: {v['error'][:140]}"))
        ay = top + 10
        for colour, text in alerts[:3]:
            tw = F["banner"].getlength(text)
            bx = M + 12
            d.rounded_rectangle((bx, ay, bx + tw + 28, ay + 32), radius=8, fill=(30, 12, 14) if colour == ERR
                                else (34, 26, 8), outline=colour, width=1)
            d.text((bx + 14, ay + 6), text, font=F["banner"], fill=colour)
            ay += 40
        # caption under the picture
        cy = top + cam_h + 12
        what = "Camera  ·  drivable road, planned path, LiDAR obstacles" if fresh_v else \
            "Camera  ·  segmentation risk (the vision path is not running)"
        d.text((M + 16, cy), what, font=F["body_s"], fill=TEXT)
        vhz = self._hz(self.vtimes if fresh_v else self.times)
        age = now - (self.vimg_t if fresh_v else self.img_t) if (self.vimg_t or self.img_t) else None
        right = f"{vhz:.1f} Hz  ·  last frame {age:.1f} s ago" if age is not None else "no frame yet"
        d.text((M + LEFT_W - 16 - F["body_s"].getlength(right), cy), right, font=F["body_s"],
               fill=TEXT2 if age is not None and age < 2 else WARN)

        # under the camera: the risk table (as segmentation used it), then the legend
        ry = top + cam_h + 58
        fresh_r = self.used is not None and now - self.used_t < 10.0
        rx = M
        regs = self.used if fresh_r else v.get("regions", [])
        by_label = {r.get("label"): r for r in regs}
        if fresh_r and self.legend:      # every label SAN gave, largest first; the VLM's carry their risk
            chips = [(by_label.get(e["label"]) or {"label": e["label"], "risk": None, "extra": True}, tuple(e["rgb"]))
                     for e in self.legend]
        else:
            chips = [(r, None) for r in regs]
        for r, dot in chips[:12]:
            if r.get("extra"):                           # SAN's own word, no risk from the VLM
                label, colour = r["label"], (90, 98, 110)
            elif r.get("risk") is None:                  # overhead: not ground, not an obstacle
                label, colour = f"{r['label']} · {r.get('note') or 'overhead'}", (90, 98, 110)
            else:
                label = f"{r['label']}  {r['risk']:.1f}{'  · preferred' if r.get('preferred') else ''}"
                if r.get("note"):
                    label += f"  ({r['note']})"
                colour = risk_colour(r["risk"])
            tw = F["chip"].getlength(label) + 26
            if rx + tw > M + LEFT_W:
                break
            d.rounded_rectangle((rx, ry, rx + tw, ry + 28), radius=14, fill=PANEL, outline=colour, width=2)
            d.ellipse((rx + 10, ry + 10, rx + 18, ry + 18), fill=dot or colour)
            d.text((rx + 22, ry + 5), label, font=F["chip"], fill=TEXT)
            rx += tw + 8
        ly = ry + 40
        lx = M
        for name, col, kind in LEGEND:
            if kind == "fill":
                d.rounded_rectangle((lx, ly + 3, lx + 16, ly + 15), radius=3, fill=col)
            elif kind == "dot":
                d.ellipse((lx + 4, ly + 5, lx + 12, ly + 13), fill=col)
            elif kind == "arrow":
                d.line((lx, ly + 9, lx + 16, ly + 9), fill=col, width=3)
                d.polygon([(lx + 16, ly + 4), (lx + 16, ly + 14), (lx + 21, ly + 9)], fill=col)
            else:
                d.line((lx, ly + 9, lx + 16, ly + 9), fill=col, width=4)
            d.text((lx + 24, ly + 1), name, font=F["small"], fill=TEXT2)
            lx += 24 + F["small"].getlength(name) + 22
        d.text((M, ly + 24), "chips: dot = the label's colour in Segmentation, outline = risk (0 drive on it … "
                             "1 keep off, grey none)   ·   preferred = the surface to keep to   ·   grey = overhead "
                             "(above the vehicle, by the LiDAR's height)", font=F["small"], fill=MUTED)

        # right, top: the path planning
        py, ph = top, 420
        self._panel(d, (RIGHT_X, py, RIGHT_W, ph), "Path planning")
        planner = (st.get("planner") or "—").upper()
        bw = F["pill"].getlength(planner) + 24
        d.rounded_rectangle((RIGHT_X + RIGHT_W - 16 - bw, py + 10, RIGHT_X + RIGHT_W - 16, py + 34), radius=12,
                            fill=PANEL2, outline=ACCENT)
        d.text((RIGHT_X + RIGHT_W - 4 - bw, py + 14), planner, font=F["pill"], fill=ACCENT)
        length = st.get("length_m")
        d.text((RIGHT_X + 16, py + 42), f"{length:.1f} m" if length is not None else "—", font=F["big"], fill=TEXT)
        end = st.get("end", "—")
        full = end in ("length", "goal")
        kx, ky, kcol = RIGHT_X + 16, py + 92, 220
        for line in wrap(f"ends: {end}", F["body_s"], kcol)[:3]:
            d.text((kx, ky - 6), line, font=F["body_s"], fill=TEXT2 if full else WARN)
            ky += 18
        ky += 10
        lid = st.get("lidar")
        cm = st.get("colour_model") or {}
        src = {"camera": "camera road", "lidar": "LiDAR way out", "route": "GPS route (no road seen)"}.get(
            st.get("source"), st.get("source") or "—")
        if st.get("held_s") is not None:            # the camera's last road, kept through a bad moment
            src = f"camera road (kept {st['held_s']:.1f} s)"
        elif st.get("source") == "camera" and (st.get("without_camera_s") or 0) >= 0.3:
            src = f"waiting for the road ({st['without_camera_s']:.1f} s)"
        ky = self._kv(d, kx, ky, "Source", src, kw=110)
        ky = self._kv(d, kx, ky, "GPS waypoint", f"{g:+.0f}°" if g is not None else "no route: straight on", kw=110)
        ky = self._kv(d, kx, ky, "Road model", f"{cm.get('lessons', 0)} lessons", kw=110)
        rm = st.get("rough_m")
        ky = self._kv(d, kx, ky, "Off level", (f"{rm * 100:.0f} cm (mean, its path)" if rm is not None else "—"),
                      TEXT if rm is None or rm < 0.1 else WARN, kw=110)
        if isinstance(lid, dict):
            ky = self._kv(d, kx, ky, "LiDAR", f"{lid.get('obstacle_cells', 0)} obstacle cells", kw=110)
            ky = self._kv(d, kx, ky, "  by camera", f"{lid.get('points_dismissed_by_camera', 0)} pts dismissed",
                          TEXT2, kw=110)
        else:
            ky = self._kv(d, kx, ky, "LiDAR", "not used (no fresh scan)", WARN, kw=110)
        sa = st.get("segmentation_age_s", seg_age)
        self._kv(d, kx, ky, "Segmentation", f"{sa:.1f} s ago" if sa is not None else "—",
                 TEXT if sa is not None and sa < 3 else WARN, kw=110)
        bx = RIGHT_X + 16 + kcol + 16
        bev_box = (bx, py + 44, RIGHT_X + RIGHT_W - 16 - bx, ph - 74)
        d.rounded_rectangle((bev_box[0], bev_box[1], bev_box[0] + bev_box[2], bev_box[1] + bev_box[3]), radius=6,
                            fill=PANEL2)
        if self.bev is not None and now - self.bev_t < 5.0:
            self._paste(canvas, self.bev, (bev_box[0] + 2, bev_box[1] + 2, bev_box[2] - 4, bev_box[3] - 4))
        else:
            d.text((bev_box[0] + 12, bev_box[1] + 12), "from above: waiting", font=F["small"], fill=MUTED)
        d.text((bev_box[0], py + ph - 26), "from above, vehicle pointing up", font=F["small"], fill=MUTED)

        # right, middle: the layers behind it
        ly0, lh = py + ph + GAP, 240
        self._panel(d, (RIGHT_X, ly0, RIGHT_W, lh), "Perception layers")
        tw_ = (RIGHT_W - 32 - 2 * 12) // 3
        th_ = lh - 74
        seg_l = self.labels is not None and now - self.labels_t < 5.0
        for i, (title, img, t) in enumerate((("Segmentation, all labels" if seg_l else "Segmentation (risk)",
                                              self.labels if seg_l else self.img, self.labels_t if seg_l else self.img_t),
                                             ("Drivable probability", self.drive, self.drive_t),
                                             ("Cost & image path", self.cost, self.cost_t))):
            tx = RIGHT_X + 16 + i * (tw_ + 12)
            d.rounded_rectangle((tx, ly0 + 44, tx + tw_, ly0 + 44 + th_), radius=6, fill=PANEL2)
            if img is not None and now - t < 5.0:
                self._paste(canvas, img, (tx + 2, ly0 + 46, tw_ - 4, th_ - 4))
            else:
                d.text((tx + 10, ly0 + 54), "waiting", font=F["small"], fill=MUTED)
            d.text((tx, ly0 + 50 + th_), title, font=F["small"], fill=TEXT2)

        # right, bottom: the VLM
        vy0 = ly0 + lh + GAP
        vh = H - M - vy0
        self._panel(d, (RIGHT_X, vy0, RIGHT_W, vh), "VLM" + (f"  ·  {v.get('model', '')}" if v else ""))
        ix, iw = RIGHT_X + 16, RIGHT_W - 32
        ymax = vy0 + vh - 12
        if not v:
            self._block(d, ix, vy0 + 44, iw, ymax, "No answer yet",
                        "vlm_node publishes /ugv/semantics/vlm_debug after each request. No VLM server "
                        "(./scripts/run/module/vlm.sh) = the segmentation runs on its fixed labels and this stays empty.",
                        F["body_s"], TEXT2)
        else:
            state = "OK" if v.get("ok") else "FAILED"
            line = f"{state}  ·  {v.get('latency_s', 0):.1f} s  ·  {vlm_age:.0f} s ago  ·  asked because: " \
                   f"{v.get('why_asked', '')}"
            d.text((ix, vy0 + 40), line, font=F["small"], fill=OK if v.get("ok") else ERR)
            y = vy0 + 64
            if v.get("error"):
                y = self._block(d, ix, y, iw, ymax, "Error", v["error"], F["body_s"], ERR, max_lines=3)
            y = self._block(d, ix, y, iw, ymax, "Scene", f"“{v.get('scene', '')}”", F["body"], TEXT, max_lines=3)
            y = self._block(d, ix, y, iw, ymax, "Notes", v.get("notes", "") or "-", F["body_s"], TEXT, max_lines=4)
            y = self._block(d, ix, y, iw, ymax, "Answer, as the model gave it", v.get("answer", ""), F["mono"],
                            TEXT2, max_lines=3)
            y = self._block(d, ix, y, iw, ymax, "Prompt (user)", v.get("user", ""), F["small"], TEXT2, max_lines=3)
            self._block(d, ix, y, iw, ymax, "Prompt (system)", v.get("system", ""), F["small"], MUTED, max_lines=2)
        return cv2.cvtColor(np.asarray(canvas), cv2.COLOR_RGB2BGR)


def main() -> int:
    rclpy.init()
    node = rclpy.create_node("semantics_view")
    view = View()
    sd = qos_profile_sensor_data
    node.create_subscription(CompressedImage, "/ugv/semantics/overlay/compressed", view.on_overlay, sd)
    node.create_subscription(CompressedImage, "/ugv/vision/overlay/compressed", view.on_vision_overlay, sd)
    node.create_subscription(CompressedImage, "/ugv/vision/bev/compressed", view.on_bev, sd)
    node.create_subscription(CompressedImage, "/ugv/vision/drivable/compressed", view.on_drive, 2)
    node.create_subscription(CompressedImage, "/ugv/vision/cost/compressed", view.on_cost, 2)
    node.create_subscription(String, "/ugv/vision/status", view.on_status, 5)
    node.create_subscription(String, "/ugv/semantics/regions", view.on_regions, 2)
    node.create_subscription(CompressedImage, "/ugv/semantics/labels/compressed", view.on_labels, 2)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, "/ugv/semantics/vlm_debug", view.on_vlm, latched)
    title = "UGV Perception"
    cv2.namedWindow(title, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
    cv2.resizeWindow(title, W, H)
    next_draw = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if time.monotonic() >= next_draw:
                next_draw = time.monotonic() + 0.1
                cv2.imshow(title, view.draw())
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27) or cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
