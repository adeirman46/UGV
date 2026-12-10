#!/usr/bin/env python3
"""What the semantics see, in one big window: SAM 3.1's risk overlay on the camera, large, and beside it the
VLM's latest exchange: its scene, its notes and risk table, its whole answer, and the prompt it was given.

    python3 ugv/tools/semantics/semantics_view.py          (autonomy.sh opens it, with a display; --no-gui: not)

    in  /ugv/semantics/overlay/compressed   risk_segmentation_node: each region tinted by its risk
        /ugv/semantics/vlm_debug            vlm_node: {system, user, answer, scene, notes, regions, latency_s, ...}

q or Esc closes the window.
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
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import CompressedImage  # noqa: E402
from std_msgs.msg import String  # noqa: E402

W, H = 1680, 900          # the canvas; the window scales it
IMG_W = 1060              # the overlay's width on it
FONT = cv2.FONT_HERSHEY_SIMPLEX
WHITE, GREY, DIM = (240, 240, 240), (170, 170, 170), (110, 110, 110)
ACCENT, AMBER, RED = (166, 230, 46), (71, 181, 255), (92, 92, 255)


def risk_colour(r: float):
    """0 green .. 0.5 amber .. 1 red (BGR)."""
    r = max(0.0, min(1.0, r))
    return (60, int(220 * (1 - r) + 40 * r), int(80 + 175 * min(1.0, 2 * r)))


def wrap(text: str, width_px: int, scale: float):
    lines = []
    for para in (text or "").splitlines() or [""]:
        words, cur = para.split(), ""
        for w in words:
            cand = (cur + " " + w).strip()
            if cv2.getTextSize(cand, FONT, scale, 1)[0][0] <= width_px:
                cur = cand
            else:
                if cur:
                    lines.append(cur)
                cur = w
        lines.append(cur)
    return lines


class View:
    def __init__(self) -> None:
        self.img = None
        self.img_t = 0.0
        self.times = []
        self.vlm = None
        self.vlm_t = 0.0

    def on_overlay(self, msg) -> None:
        img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if img is not None:
            self.img, self.img_t = img, time.monotonic()
            self.times = (self.times + [self.img_t])[-20:]

    def on_vlm(self, msg) -> None:
        try:
            self.vlm, self.vlm_t = json.loads(msg.data), time.time()
        except ValueError:
            pass

    def text(self, c, s, x, y, scale=0.55, colour=WHITE, thick=1):
        cv2.putText(c, s, (x, y), FONT, scale, colour, thick, cv2.LINE_AA)

    def block(self, c, title, body, x, y, w, y_max, scale=0.5, colour=GREY, max_lines=None):
        """A titled, wrapped paragraph; returns the y after it (clipped at y_max)."""
        if y > y_max - 30:
            return y
        self.text(c, title, x, y, 0.5, ACCENT, 1)
        y += 22
        lines = wrap(body or "-", w, scale)
        if max_lines and len(lines) > max_lines:
            lines = lines[:max_lines - 1] + ["..."]
        for ln in lines:
            if y > y_max:
                self.text(c, "...", x, y_max, scale, DIM)
                return y_max + 10
            self.text(c, ln, x, y, scale, colour)
            y += int(26 * scale / 0.5)
        return y + 10

    def draw(self) -> np.ndarray:
        c = np.full((H, W, 3), (24, 18, 14), np.uint8)
        # left: the overlay, as big as fits
        if self.img is not None:
            h, w = self.img.shape[:2]
            s = min(IMG_W / w, (H - 140) / h)
            big = cv2.resize(self.img, (int(w * s), int(h * s)), interpolation=cv2.INTER_LINEAR)
            c[20:20 + big.shape[0], 20:20 + big.shape[1]] = big
            t = self.times
            hz = (len(t) - 1) / (t[-1] - t[0]) if len(t) > 1 and t[-1] > t[0] else 0.0
            age = time.monotonic() - self.img_t
            self.text(c, f"SAM 3.1 risk overlay   {hz:.1f} Hz   last frame {age:.1f} s ago", 20, 20 + big.shape[0] + 30,
                      0.6, WHITE if age < 2 else AMBER)
            yb = 20 + big.shape[0] + 80
        else:
            self.text(c, "waiting for /ugv/semantics/overlay/compressed (risk_segmentation_node) ...", 30, 300, 0.7, GREY)
            yb = 360
        # under the overlay: the risk table
        v = self.vlm or {}
        x = 20
        for r in v.get("regions", [])[:8]:
            label = f"{r['label']} {r['risk']:.1f}{' *' if r.get('preferred') else ''}"
            tw = cv2.getTextSize(label, FONT, 0.55, 1)[0][0] + 20
            if x + tw > IMG_W + 20:
                break
            cv2.rectangle(c, (x, yb - 22), (x + tw, yb + 8), risk_colour(r["risk"]), -1)
            self.text(c, label, x + 10, yb, 0.55, (20, 20, 20), 1)
            x += tw + 8
        if v.get("regions"):
            self.text(c, "risk 0 = drive on it .. 1 = keep off;  * = preferred", 20, yb + 34, 0.45, DIM)

        # right: the VLM
        px, pw = IMG_W + 50, W - IMG_W - 70
        cv2.line(c, (px - 20, 20), (px - 20, H - 20), (60, 60, 60), 1)
        if not v:
            self.text(c, "VLM: no answer yet", px, 50, 0.7, AMBER)
            self.block(c, "WHY", "vlm_node publishes /ugv/semantics/vlm_debug after each request. No VLM server "
                       "(./scripts/run/module/vlm.sh) = SAM 3.1 runs on its fixed labels and this stays empty.",
                       px, 90, pw, H - 30)
            return c
        age = time.time() - float(v.get("t", 0))
        head = (f"VLM {v.get('model', '')}  {'OK' if v.get('ok') else 'FAILED'}  {v.get('latency_s', 0):.1f} s  "
                f"({age:.0f} s ago)")
        self.text(c, head, px, 45, 0.6, ACCENT if v.get("ok") else RED, 2)
        self.text(c, f"asked because: {v.get('why_asked', '')}", px, 70, 0.45, DIM)
        y = 105
        if v.get("error"):
            y = self.block(c, "ERROR", v["error"], px, y, pw, H - 30, colour=RED, max_lines=4)
        y = self.block(c, "SCENE", f'"{v.get("scene", "")}"', px, y, pw, H - 30, 0.62, WHITE, max_lines=4)
        y = self.block(c, "NOTES", v.get("notes", "") or "-", px, y, pw, H - 30, 0.55, WHITE, max_lines=6)
        y = self.block(c, "ANSWER (as the model gave it)", v.get("answer", ""), px, y, pw, H - 200, 0.42, GREY,
                       max_lines=10)
        y = self.block(c, "PROMPT (user)", v.get("user", ""), px, y, pw, H - 30, 0.42, GREY, max_lines=10)
        self.block(c, "PROMPT (system)", v.get("system", ""), px, y, pw, H - 20, 0.4, DIM, max_lines=6)
        return c


def main() -> int:
    rclpy.init()
    node = rclpy.create_node("semantics_view")
    view = View()
    node.create_subscription(CompressedImage, "/ugv/semantics/overlay/compressed", view.on_overlay,
                             qos_profile_sensor_data)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, "/ugv/semantics/vlm_debug", view.on_vlm, latched)
    title = "UGV semantics: SAM 3.1 + VLM"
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
