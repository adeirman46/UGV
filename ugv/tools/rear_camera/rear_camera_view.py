#!/usr/bin/env python3
"""The SIYI A2 mini rear camera: its video in a window, its tilt on the keyboard.

    python3 ugv/tools/rear_camera/rear_camera_view.py
    python3 ugv/tools/rear_camera/rear_camera_view.py --no-sbus        video only, no Teensy
    python3 ugv/tools/rear_camera/rear_camera_view.py --spring         tilt moves only while W/S is held
    python3 ugv/tools/rear_camera/rear_camera_view.py --tilt-ch 15     another S.Bus channel

Video: RTSP straight from the camera (rtsp://192.168.144.25:8554/main.264) on
the DGX's Ethernet port. Tilt, two ways:
  --control pwm   (default) the Teensy's 50 Hz PWM on pin 3 into the camera's brown
                  PWM wire, as SIYI's own radios drive it; W/S move CH15, which the
                  PWM follows. S.Bus stays off unless --sbus (--plain-sbus flips it).
  --control sdk   SIYI's gimbal SDK over the same Ethernet, UDP 37260
                  (siyi_udp.py, the same frames as github.com/mzahana/siyi_sdk).
                  W/S held = tilt at --sdk-speed, released = stop. No Teensy.
Normally started by scripts/run/module/rear_camera.sh.

Keys
  W / S      tilt up / down (hold to keep going)
  A / D      pan, only with --pan-ch: the A2 mini itself has no pan axis
  space      back to centre (1500 us)
  [ / ]      move W/S to the previous / next S.Bus channel, to find the one the
             camera listens to. The channel left behind goes back to 1500.
  q / Esc    quit

W/S works like the dial SIYI's MK15 uses for this camera: each press moves it
one step and it stays where it is left. The manual does not say whether the
camera reads that as an ANGLE or a SPEED. If it keeps turning after you let go,
it is a speed: use --spring, which holds the channel off centre only while a key
is down.
"""

from __future__ import annotations

import argparse
import os
import socket
import subprocess
import sys
import threading
import time
from urllib.parse import urlsplit

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "semantics"))
from gui_cv2 import load  # noqa: E402  (Ubuntu's cv2: the container's pip one has no GUI)

cv2 = load()
import numpy as np  # noqa: E402

from siyi_sbus import CENTER_US, SbusLink  # noqa: E402
from siyi_udp import SiyiUdp  # noqa: E402

DEFAULT_URL = "rtsp://192.168.144.25:8554/main.264"
SPRING_RELEASE_S = 0.15     # held keys auto-repeat every ~40 ms once repeating starts
SDK_RELEASE_S = 0.6         # longer: bridges the ~0.5 s before a held key starts repeating
RESEND_S = 0.5              # re-send unchanged values, so a Teensy that rebooted catches up
STALE_S = 1.0

GREEN, RED, YELLOW, WHITE, GREY = (90, 220, 90), (80, 80, 255), (60, 210, 240), (240, 240, 240), (150, 150, 150)


class Stream(threading.Thread):
    """Reads the camera in the background and keeps only the newest frame, so
    the window shows now rather than a queue of the past, and the keys keep
    working while the stream reconnects."""

    def __init__(self, url: str, transport: str, latency_ms: int) -> None:
        super().__init__(daemon=True)
        self.url, self.transport, self.latency_ms = url, transport, latency_ms
        parts = urlsplit(url)
        self.host, self.port = parts.hostname or "", parts.port or 554
        self.state = "starting"
        self.backend = ""
        self.fps = 0.0
        self._frame = None
        self._frame_t = 0.0
        self._lock = threading.Lock()
        self._stop = threading.Event()

    def latest(self):
        with self._lock:
            return self._frame, self._frame_t

    def stop(self) -> None:
        self._stop.set()

    def _on_link(self) -> bool:
        """True when the camera's address is on a DGX port directly, not
        reached through a gateway. Without this the TCP test below lies: with
        the camera's port down, 192.168.144.25 is routed to the 4G router, and
        something on that network accepts port 8554 for ANY address (measured:
        10.99.99.99:8554 "connects" in 20 ms)."""
        try:
            out = subprocess.run(["ip", "-o", "route", "get", self.host],
                                 capture_output=True, text=True, timeout=2).stdout
        except (OSError, subprocess.SubprocessError):
            return True             # no `ip`: cannot tell, let the TCP test decide
        return bool(out) and " via " not in out

    def _reachable(self) -> bool:
        """A plain TCP connect to the RTSP port: says "no cable / no address"
        in 1.5 s, where an RTSP open would hang for 20 s and then say nothing."""
        try:
            with socket.create_connection((self.host, self.port), timeout=1.5):
                return True
        except OSError:
            return False

    def _open(self):
        # decodebin, not rtph264depay: the A2 mini can be set to H.265 in
        # SIYI's app, and the path still says main.264 when it is.
        pipeline = (f'rtspsrc location="{self.url}" latency={self.latency_ms} protocols={self.transport} ! '
                    "decodebin ! videoconvert ! video/x-raw,format=BGR ! "
                    "appsink drop=true max-buffers=1 sync=false")
        cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
        if cap.isOpened():
            return cap, "gstreamer"
        cap.release()
        os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = \
            f"rtsp_transport;{self.transport}|fflags;nobuffer|flags;low_delay"
        cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG)
        if cap.isOpened():
            return cap, "ffmpeg"
        cap.release()
        return None, ""

    def run(self) -> None:
        while not self._stop.is_set():
            if not self._on_link():
                self.state = f"no link: no DGX port is on {self.host}'s network"
                self._stop.wait(2.0)
                continue
            if not self._reachable():
                self.state = f"no answer from {self.host}:{self.port}"
                self._stop.wait(2.0)
                continue
            self.state = "opening the stream"
            cap, self.backend = self._open()
            if cap is None:
                self.state = "camera answers, but the stream would not open"
                self._stop.wait(2.0)
                continue
            self.state = "live"
            n, t0 = 0, time.monotonic()
            while not self._stop.is_set():
                ok, frame = cap.read()
                if not ok:
                    self.state = "stream dropped, reconnecting"
                    break
                now = time.monotonic()
                with self._lock:
                    self._frame, self._frame_t = frame, now
                n += 1
                if now - t0 >= 1.0:
                    self.fps, n, t0 = n / (now - t0), 0, now
            cap.release()
            self.fps = 0.0
            self._stop.wait(0.5)


def put(img, text: str, org, color, scale: float) -> None:
    """Text with a dark outline: readable on sky and on asphalt."""
    th = max(1, int(round(scale * 2)))
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), th + 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, th, cv2.LINE_AA)


def gauge(img, us: int, lo: int, hi: int, scale: float) -> None:
    """A vertical bar on the right edge: where the tilt channel sits, lo..hi."""
    h, w = img.shape[:2]
    x, y0, y1 = w - int(40 * scale / 0.6), int(h * 0.2), int(h * 0.8)
    bw = max(6, int(10 * scale / 0.6))
    cv2.rectangle(img, (x, y0), (x + bw, y1), (0, 0, 0), -1)
    cv2.rectangle(img, (x, y0), (x + bw, y1), GREY, 1)
    yc = y1 - int((CENTER_US - lo) / (hi - lo) * (y1 - y0))
    cv2.line(img, (x - 4, yc), (x + bw + 4, yc), GREY, 1)
    y = y1 - int((us - lo) / (hi - lo) * (y1 - y0))
    cv2.rectangle(img, (x - 3, y - 3), (x + bw + 3, y + 3), YELLOW, -1)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default=os.environ.get("SIYI_RTSP_URL", DEFAULT_URL))
    ap.add_argument("--transport", choices=("tcp", "udp"), default="tcp",
                    help="RTSP transport (default tcp; try udp if the stream will not start)")
    ap.add_argument("--latency", type=int, default=0, help="rtspsrc jitter buffer, ms (default 0)")
    ap.add_argument("--control", choices=("pwm", "sdk"), default="pwm",
                    help="tilt by the Teensy's PWM (default) or SIYI's SDK over Ethernet")
    ap.add_argument("--sbus", action="store_true", help="with --control pwm: also send S.Bus on pin 1")
    ap.add_argument("--sdk-speed", type=int, default=50, help="--control sdk: tilt speed while held, 1..100 (default 50)")
    ap.add_argument("--port", help="the Teensy's serial port (default: found by its USB name, SIYI-SBUS)")
    ap.add_argument("--no-sbus", action="store_true", help="video only: no Teensy")
    ap.add_argument("--tilt-ch", type=int, default=15, help="S.Bus channel for W/S (default 15, SIYI's)")
    ap.add_argument("--plain-sbus", action="store_true",
                    help="send S.Bus un-inverted (the Teensy's I 0) instead of standard inverted")
    ap.add_argument("--pan-ch", type=int, default=0, help="S.Bus channel for A/D (default 0 = off)")
    ap.add_argument("--step", type=int, default=25, help="us per W/S press (default 25)")
    ap.add_argument("--spring", action="store_true",
                    help="off centre only while a key is held: for a camera that turns at a speed")
    ap.add_argument("--rate", type=int, default=250, help="with --spring: us off centre while held (default 250)")
    # Narrow on purpose. Driven to 1950 us, the gimbal went to an end and STALLED,
    # its motor getting hot: widen only after checking the head moves freely there.
    ap.add_argument("--min", type=int, default=1300, help="lowest pulse width sent, us (default 1300)")
    ap.add_argument("--max", type=int, default=1700, help="highest pulse width sent, us (default 1700)")
    ap.add_argument("--invert", action="store_true", help="swap the direction of W/S and A/D")
    args = ap.parse_args()

    if not 1 <= args.tilt_ch <= 16:
        ap.error("--tilt-ch must be 1..16")
    if not 0 <= args.pan_ch <= 16 or (args.pan_ch and args.pan_ch == args.tilt_ch):
        ap.error("--pan-ch must be 0 (off) or 1..16, and not the tilt channel")
    if not 880 <= args.min < CENTER_US < args.max <= 2159:
        ap.error("need 880 <= --min < 1500 < --max <= 2159")
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        print("no display: this opens a window. Over ssh use: rear_camera.sh --check / --sweep", file=sys.stderr)
        return 2

    use_sdk = args.control == "sdk"
    sdk = SiyiUdp(urlsplit(args.url).hostname or "192.168.144.25") if use_sdk else None
    sdk_speed, sdk_sent = 0, 0.0
    link = None if (args.no_sbus or use_sdk) else SbusLink(args.port)
    if link is not None:
        if link.open():
            link.send("O 1" if args.sbus else "O 0")            # S.Bus on only if asked
            link.send("I 0" if args.plain_sbus else "I 1")      # its polarity
            link.send(f"P {args.tilt_ch}")                      # the PWM follows the tilt channel
            print(f"Teensy: {link.open_port}  (PWM pin 3 follows CH{args.tilt_ch}"
                  f"{', S.Bus on' if args.sbus else ', S.Bus off'})", flush=True)
        else:
            print(f"S.Bus: {link.error} — video only until it appears", flush=True)

    stream = Stream(args.url, args.transport, args.latency)
    stream.start()

    title = "rear camera"
    cv2.namedWindow(title, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
    cv2.resizeWindow(title, 1280, 720)

    def clamp(us: float) -> int:
        return int(max(args.min, min(args.max, us)))

    sign = -1 if args.invert else 1
    tilt_ch, tilt, pan = args.tilt_ch, CENTER_US, CENTER_US
    last_tilt_key = last_pan_key = 0.0
    sent: dict[int, tuple[int, float]] = {}
    note, note_until = "", 0.0
    printed_state = ""

    def push(ch: int, us: int, force: bool = False) -> None:
        if link is None or ch <= 0:
            return
        now = time.monotonic()
        prev = sent.get(ch)
        if not force and prev and prev[0] == us and now - prev[1] < RESEND_S:
            return
        if link.set(ch, us):
            sent[ch] = (us, now)
        else:
            sent.pop(ch, None)

    try:
        while True:
            now = time.monotonic()
            frame, frame_t = stream.latest()
            if frame is None:
                img = np.full((720, 1280, 3), 30, np.uint8)
            else:
                img = frame.copy()
            h, w = img.shape[:2]
            s = 0.6 * w / 1280
            lh = int(32 * s / 0.6)

            # ── video state, top left ─────────────────────────────────────────
            if stream.state == "live" and frame is not None and now - frame_t < STALE_S:
                put(img, f"REAR  {stream.fps:4.1f} fps  {w}x{h}  {stream.backend}", (12, lh), GREEN, s)
            else:
                state = stream.state
                if stream.state == "live" and frame is not None:
                    state = f"frozen for {now - frame_t:.0f} s"
                put(img, f"REAR  {state}", (12, lh), RED, s)
                if state.startswith(("no answer", "no link")):
                    put(img, "check: 12 V, RJ45 pins 1 2 3 6, a 192.168.144.x address on the DGX",
                        (12, 2 * lh), RED, s * 0.8)
                    put(img, "    ./scripts/run/module/rear_camera.sh --check", (12, 3 * lh), RED, s * 0.8)
            if stream.state != printed_state:
                print(f"video: {stream.state}", flush=True)
                printed_state = stream.state

            # ── tilt control state, bottom left ───────────────────────────────
            if use_sdk:
                moving = f"tilting {sdk_speed:+d}" if sdk_speed else "stopped"
                put(img, f"tilt: SIYI SDK over Ethernet (UDP {sdk.addr[1]})  {moving}",
                    (12, h - 2 * lh), RED if sdk.error else GREEN, s)
                if sdk.error:
                    put(img, f"SDK: {sdk.error}", (12, h - 3 * lh), RED, s * 0.8)
                put(img, "W/S hold to tilt  space centre  q quit", (12, h - lh // 2), GREY, s * 0.85)
            elif link is None:
                put(img, "Teensy off (--no-sbus): video only", (12, h - 3 * lh), GREY, s)
            elif link.connected:
                put(img, f"PWM pin 3 via {os.path.basename(link.open_port)}", (12, h - 3 * lh), GREEN, s)
            else:
                put(img, f"Teensy: {link.error}", (12, h - 3 * lh), RED, s * 0.8)
            if not use_sdk:
                mode = "spring" if args.spring else "dial"
                pan_txt = f"pan CH{args.pan_ch} {pan} us" if args.pan_ch else "pan: none (A2 mini)"
                put(img, f"tilt CH{tilt_ch} {tilt} us   {pan_txt}   [{mode}]", (12, h - 2 * lh), WHITE, s)
                put(img, "W/S tilt  A/D pan  space centre  [ ] channel  q quit", (12, h - lh // 2), GREY, s * 0.85)
            if now < note_until:
                put(img, note, (12, h - 4 * lh), YELLOW, s)
            if not use_sdk:
                gauge(img, tilt, args.min, args.max, s)

            cv2.imshow(title, img)
            key = cv2.waitKey(15)
            now = time.monotonic()
            c = chr(key & 0xFF).lower() if key != -1 else ""
            if key != -1 and (key & 0xFF) == 27 or c == "q":
                print("quit: q / Esc pressed", flush=True)
                break
            if use_sdk and c in ("w", "s"):
                sdk_speed = sign * max(1, min(100, args.sdk_speed)) * (1 if c == "w" else -1)
                last_tilt_key = now
            elif use_sdk and c == " ":
                sdk_speed = 0
                sdk.speed(0)
                sdk.center()
            elif c in ("w", "s"):
                d = sign * (1 if c == "w" else -1)
                tilt = clamp(CENTER_US + d * args.rate) if args.spring else clamp(tilt + d * args.step)
                last_tilt_key = now
            elif c in ("a", "d"):
                if args.pan_ch:
                    d = sign * (1 if c == "d" else -1)
                    pan = clamp(CENTER_US + d * args.rate) if args.spring else clamp(pan + d * args.step)
                    last_pan_key = now
                else:
                    note, note_until = "A/D: the A2 mini has no pan axis (--pan-ch N drives a channel)", now + 2.5
            elif c == " ":
                tilt = pan = CENTER_US
            elif c in ("[", "]"):
                new = tilt_ch
                while True:
                    new = (new + (1 if c == "]" else -1) - 1) % 16 + 1
                    if new != args.pan_ch:
                        break
                push(tilt_ch, CENTER_US, force=True)     # the one left behind: centred
                tilt_ch, tilt = new, CENTER_US
                if link is not None:
                    link.send(f"P {tilt_ch}")            # the PWM follows the new channel
                note, note_until = f"W/S now drive CH{tilt_ch}", now + 2.0

            if use_sdk:
                if sdk_speed and now - last_tilt_key > SDK_RELEASE_S:
                    sdk_speed = 0
                    sdk.speed(0)                      # released: stop
                if sdk_speed and now - sdk_sent > 0.1:
                    sdk.speed(sdk_speed)              # held: keep it turning
                    sdk_sent = now
            if args.spring:
                if now - last_tilt_key > SPRING_RELEASE_S:
                    tilt = CENTER_US
                if now - last_pan_key > SPRING_RELEASE_S:
                    pan = CENTER_US
            push(tilt_ch, tilt)
            push(args.pan_ch, pan)

            if cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                print("quit: the window was closed", flush=True)
                break
    except KeyboardInterrupt:
        print("quit: Ctrl-C", flush=True)
    finally:
        if sdk is not None:
            for _ in range(3):
                sdk.speed(0)
        if link is not None:
            if args.spring:          # a speed left off centre keeps the camera turning
                push(tilt_ch, CENTER_US, force=True)
                push(args.pan_ch, CENTER_US, force=True)
            link.close()
        stream.stop()
        cv2.destroyAllWindows()
    # Not a normal return: the video thread may be blocked inside GStreamer, and
    # interpreter shutdown cancelling it aborts with "FATAL: exception not
    # rethrown". Everything that needed closing is closed above.
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    sys.exit(main())
