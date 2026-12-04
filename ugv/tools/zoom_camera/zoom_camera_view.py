#!/usr/bin/env python3
"""The 36x zoom camera: its video in a window, zoom and focus on the keyboard.

    python3 ugv/tools/zoom_camera/zoom_camera_view.py
    python3 ugv/tools/zoom_camera/zoom_camera_view.py --profile 1        the sub stream: less lag
    python3 ugv/tools/zoom_camera/zoom_camera_view.py --host 192.168.1.161 --password ''
    python3 ugv/tools/zoom_camera/zoom_camera_view.py --url rtsp://...   video from this URL instead

Normally started by scripts/run/module/zoom_camera.sh. Video is the RTSP URL
the camera gives over ONVIF (or --url); zoom and focus go over ONVIF too
(onvif_cam.py), from a background thread, so a slow camera never stalls the
window.

Keys
  W or +     zoom in  (hold)          S or -     zoom out (hold)
  F          focus far (hold)         N          focus near (hold)
  A          autofocus on             M          manual focus
  [ ]        zoom speed down / up     0          all the way out (wide)
  1..9       go to preset 1..9        P then 1..9   store the zoom as preset 1..9
  C          save this frame to outputs/zoom_camera/
  space      stop                     q / Esc    quit

A held key zooms; letting go stops it, about half a second later: that is how
long the keyboard waits before it starts repeating, and a release cannot be
told from that pause any sooner. At 36x, lower the speed with [ for small
moves. The camera's own Timeout (onvif_cam.py) stops it as well, if this
program dies mid-zoom.
"""

from __future__ import annotations

import argparse
import os
import queue
import socket
import sys
import threading
import time
from urllib.parse import urlsplit

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "semantics"))

import onvif_cam as oc  # noqa: E402


def _load_cv2():
    """An OpenCV that can open a window. gui_cv2 picks Ubuntu's, which the
    DGX image needs; where that one cannot load (an image whose pip numpy is
    2.x), the pip OpenCV, which on the dev image has a Qt GUI."""
    try:
        from gui_cv2 import load
        return load()
    except ImportError:
        sys.modules.pop("cv2", None)
        import cv2
        return cv2


cv2 = _load_cv2()
import numpy as np  # noqa: E402

RELEASE_S = 0.6          # bridges the ~0.5 s before a held key starts repeating
KEEPALIVE_S = 2.0        # re-send a held zoom before the camera's own timeout (3 s) ends it
MOVE_TIMEOUT_S = 3.0
POLL_S = 0.3             # zoom position for the gauge
STALE_S = 1.0

GREEN, RED, YELLOW, WHITE, GREY = (90, 220, 90), (80, 80, 255), (60, 210, 240), (240, 240, 240), (150, 150, 150)


def put(img, text: str, org, color, scale: float) -> None:
    """Text with a dark outline: readable on sky and on asphalt."""
    th = max(1, int(round(scale * 2)))
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), th + 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, th, cv2.LINE_AA)


class Stream(threading.Thread):
    """Reads the RTSP stream in the background and keeps only the newest
    frame, so the window shows now and not a queue of the past.

    The same idea as rear_camera_view.Stream, not an import of it: that
    module opens pyserial and the Teensy link as it loads."""

    def __init__(self, url: str, transport: str, latency_ms: int) -> None:
        super().__init__(daemon=True)
        self.url, self.transport, self.latency_ms = url, transport, latency_ms
        p = urlsplit(url)
        self.host, self.port = p.hostname or "", p.port or 554
        self.state, self.backend, self.fps = "starting", "", 0.0
        self._frame, self._frame_t = None, 0.0
        self._lock = threading.Lock()
        self._stop = threading.Event()

    def latest(self):
        with self._lock:
            return self._frame, self._frame_t

    def stop(self) -> None:
        self._stop.set()

    def _open(self):
        # decodebin: the camera does H.265 or H.264, whichever its web page says.
        pipeline = (f'rtspsrc location="{self.url}" latency={self.latency_ms} protocols={self.transport} ! '
                    "decodebin ! videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1 sync=false")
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
            if not oc.on_link(self.host):
                self.state = f"no link: no port of ours is on {self.host}'s network"
                self._stop.wait(2.0)
                continue
            try:
                socket.create_connection((self.host, self.port), timeout=1.5).close()
            except OSError:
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


class Control(threading.Thread):
    """Every ONVIF call, off the UI thread. The window sets what it WANTS
    (zoom speed, focus speed) and queues one-shot commands; this thread
    turns that into requests, and polls the zoom position when idle."""

    def __init__(self, args) -> None:
        super().__init__(daemon=True)
        self.args = args
        self.cam: oc.OnvifCamera | None = None
        self.state = "connecting"
        self.error = ""
        self.rtsp = ""
        self.zoom: float | None = None
        self.moving = ""
        self.focus_mode = ""
        self.want_zoom = 0.0
        self.want_focus = 0.0
        self.jobs: queue.Queue = queue.Queue()
        self._stop = threading.Event()
        self._sent_zoom, self._sent_zoom_t = 0.0, 0.0
        self._sent_focus = 0.0
        self._polled = 0.0

    def stop(self) -> None:
        self._stop.set()

    def do(self, label: str, fn) -> None:
        """Run fn(cam) on this thread, in order."""
        self.jobs.put((label, fn))

    def _connect(self) -> bool:
        a = self.args
        try:
            cam = oc.OnvifCamera.connect(a.host, a.port, a.user, a.password, a.timeout,
                                         log=lambda m: print(f"onvif: {m}", flush=True))
            self.rtsp = cam.stream_uri(a.profile)
            print(f"onvif: video {oc.mask(self.rtsp)}", flush=True)
            try:
                self.focus_mode = cam.focus_mode(a.profile)
            except oc.OnvifError:
                self.focus_mode = ""
            self.cam, self.state, self.error = cam, "ready", ""
            return True
        except oc.AuthError as e:
            self.state, self.error = "login refused", str(e)
        except oc.OnvifError as e:
            self.state, self.error = "no ONVIF answer", str(e)
        return False

    def _call(self, label: str, fn) -> None:
        try:
            fn(self.cam)
            if self.error.startswith(label):
                self.error = ""
        except oc.OnvifError as e:
            self.error = f"{label}: {e}"
            print(f"onvif: {self.error}", flush=True)

    def run(self) -> None:
        while not self._stop.is_set() and not self._connect():
            print(f"onvif: {self.state}: {self.error} — retrying", flush=True)
            self._stop.wait(3.0)
        p = self.args.profile
        while not self._stop.is_set():
            now = time.monotonic()
            # Zoom: a change of speed, or a keep-alive before the camera's timeout.
            z = self.want_zoom
            if z != self._sent_zoom or (z and now - self._sent_zoom_t > KEEPALIVE_S):
                if z:
                    self._call("zoom", lambda c: c.zoom_continuous(z, MOVE_TIMEOUT_S, p))
                else:
                    self._call("zoom", lambda c: c.stop(p))
                self._sent_zoom, self._sent_zoom_t = z, now
            f = self.want_focus
            if f != self._sent_focus:
                if f:
                    self._call("focus", lambda c: c.focus_continuous(f, p))
                else:
                    self._call("focus", lambda c: c.focus_stop(p))
                self._sent_focus = f
            try:
                label, fn = self.jobs.get_nowait()
                self._call(label, fn)
                continue
            except queue.Empty:
                pass
            if now - self._polled > POLL_S:
                self._polled = now
                try:
                    st = self.cam.status(p)
                    self.zoom, self.moving = st.zoom, st.moving
                except oc.OnvifError:
                    pass                    # a camera without GetStatus: no gauge, nothing else lost
            self._stop.wait(0.03)

    def halt(self) -> None:
        """Stop zoom and focus now, from the calling thread: on the way out."""
        if self.cam is None:
            return
        for fn in (lambda: self.cam.stop(self.args.profile), lambda: self.cam.focus_stop(self.args.profile)):
            try:
                fn()
            except oc.OnvifError:
                pass


def gauge(img, zoom: float | None, scale: float) -> None:
    """A vertical bar on the right edge: the zoom position, wide at the bottom."""
    h, w = img.shape[:2]
    x, y0, y1 = w - int(40 * scale / 0.6), int(h * 0.2), int(h * 0.8)
    bw = max(6, int(10 * scale / 0.6))
    cv2.rectangle(img, (x, y0), (x + bw, y1), (0, 0, 0), -1)
    cv2.rectangle(img, (x, y0), (x + bw, y1), GREY, 1)
    if zoom is not None:
        y = y1 - int(zoom * (y1 - y0))
        cv2.rectangle(img, (x - 3, y - 3), (x + bw + 3, y + 3), YELLOW, -1)
    put(img, "T", (x - 2, y0 - 8), GREY, scale * 0.7)
    put(img, "W", (x - 4, y1 + int(22 * scale / 0.6)), GREY, scale * 0.7)


def save_frame(frame) -> str:
    out = os.path.join(REPO, "outputs", "zoom_camera")
    os.makedirs(out, exist_ok=True)
    path = os.path.join(out, time.strftime("zoom_%Y%m%d_%H%M%S.jpg"))
    cv2.imwrite(path, frame)
    return path


def main() -> int:
    env = os.environ
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default=env.get("ZOOM_CAM_IP"),
                    help=f"camera IP (default $ZOOM_CAM_IP, else {' then '.join(oc.DEFAULT_HOSTS)})")
    ap.add_argument("--port", type=int, default=int(env["ZOOM_CAM_ONVIF_PORT"]) if env.get("ZOOM_CAM_ONVIF_PORT") else None)
    ap.add_argument("--user", default=env.get("ZOOM_CAM_USER", oc.DEFAULT_USER))
    ap.add_argument("--password", default=env.get("ZOOM_CAM_PASSWORD"),
                    help="default $ZOOM_CAM_PASSWORD, else '123456' then empty")
    ap.add_argument("--profile", type=int, default=0, help="0 main stream (default), 1 sub stream (less lag)")
    ap.add_argument("--url", help="RTSP URL for the video, instead of the one ONVIF gives")
    ap.add_argument("--transport", choices=("tcp", "udp"), default="tcp", help="RTSP transport (default tcp)")
    ap.add_argument("--latency", type=int, default=0, help="rtspsrc jitter buffer, ms (default 0)")
    ap.add_argument("--speed", type=float, default=0.5, help="zoom speed 0.1..1 (default 0.5; [ ] change it)")
    ap.add_argument("--focus-speed", type=float, default=0.3, help="focus speed 0.1..1 (default 0.3)")
    ap.add_argument("--timeout", type=float, default=4.0, help="seconds per ONVIF request (default 4)")
    args = ap.parse_args()

    if not (env.get("DISPLAY") or env.get("WAYLAND_DISPLAY")):
        print("no display: this opens a window. Over ssh use: zoom_camera.sh --check, or onvif_cam.py", file=sys.stderr)
        return 2
    if "GUI:                           NONE" in cv2.getBuildInformation():
        print("this OpenCV is headless: run it through scripts/run/module/zoom_camera.sh (the container's has a GUI)",
              file=sys.stderr)
        return 2

    ctl = Control(args)
    ctl.start()
    stream: Stream | None = None
    if args.url:
        stream = Stream(args.url, args.transport, args.latency)
        stream.start()

    title = "zoom camera"
    cv2.namedWindow(title, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
    cv2.resizeWindow(title, 1280, 720)

    speed = max(0.1, min(1.0, args.speed))
    fspeed = max(0.1, min(1.0, args.focus_speed))
    last_zoom_key = last_focus_key = 0.0
    store_next = False
    note, note_until = "", 0.0
    printed = ""

    def say(msg: str, secs: float = 2.5) -> None:
        nonlocal note, note_until
        note, note_until = msg, time.monotonic() + secs
        print(msg, flush=True)

    try:
        while True:
            now = time.monotonic()
            if stream is None and ctl.rtsp:
                stream = Stream(ctl.rtsp, args.transport, args.latency)
                stream.start()
            frame, frame_t = stream.latest() if stream else (None, 0.0)
            img = frame.copy() if frame is not None else np.full((720, 1280, 3), 30, np.uint8)
            h, w = img.shape[:2]
            s = 0.6 * w / 1280
            lh = int(32 * s / 0.6)

            # ── video, top left ──────────────────────────────────────────────
            if stream and stream.state == "live" and frame is not None and now - frame_t < STALE_S:
                put(img, f"ZOOM  {stream.fps:4.1f} fps  {w}x{h}  {stream.backend}", (12, lh), GREEN, s)
            else:
                state = stream.state if stream else f"ONVIF: {ctl.state}"
                if stream and stream.state == "live" and frame is not None:
                    state = f"frozen for {now - frame_t:.0f} s"
                put(img, f"ZOOM  {state}", (12, lh), RED, s)
                if ctl.error and not ctl.cam:
                    put(img, ctl.error[:110], (12, 2 * lh), RED, s * 0.7)
                    put(img, "check: 12 V, the cable, 192.168.1.x on this machine:  zoom_camera.sh --check",
                        (12, 3 * lh), RED, s * 0.7)
            shown = stream.state if stream else ctl.state
            if shown != printed:
                print(f"video: {shown}", flush=True)
                printed = shown

            # ── control, bottom left ─────────────────────────────────────────
            z = f"{ctl.zoom:.2f}" if ctl.zoom is not None else "?"
            act = "zooming in" if ctl.want_zoom > 0 else "zooming out" if ctl.want_zoom < 0 else ctl.moving or ""
            put(img, f"zoom {z}  speed {speed:.1f}  focus {ctl.focus_mode or '?'}  {act}",
                (12, h - 2 * lh), GREEN if ctl.cam and not ctl.error else WHITE, s)
            if ctl.error and ctl.cam:
                put(img, ctl.error[:110], (12, h - 3 * lh), RED, s * 0.75)
            put(img, "W/S zoom  F/N focus  A/M auto/manual  [ ] speed  0 wide  1-9 preset  P+1-9 store  C save  q quit",
                (12, h - lh // 2), GREY, s * 0.75)
            if store_next:
                put(img, "store as preset: press 1..9", (12, h - 4 * lh), YELLOW, s)
            elif now < note_until:
                put(img, note, (12, h - 4 * lh), YELLOW, s)
            gauge(img, ctl.zoom, s)

            cv2.imshow(title, img)
            key = cv2.waitKey(15)
            now = time.monotonic()
            c = chr(key & 0xFF).lower() if key != -1 else ""
            if (key != -1 and (key & 0xFF) == 27) or c == "q":
                print("quit: q / Esc pressed", flush=True)
                break
            if store_next and c:
                store_next = False
                if c in "123456789":
                    ctl.do("preset", lambda cam, n=c: say(f"stored preset {n} (token {cam.set_preset(n, args.profile)})"))
                else:
                    say("not stored")
            elif c in ("w", "+", "="):
                ctl.want_zoom, last_zoom_key = speed, now
            elif c in ("s", "-", "_"):
                ctl.want_zoom, last_zoom_key = -speed, now
            elif c in ("f", "n"):
                ctl.want_focus, last_focus_key = (fspeed if c == "f" else -fspeed), now
            elif c in ("a", "m"):
                mode = "AUTO" if c == "a" else "MANUAL"

                def set_mode(cam, mode=mode):
                    cam.set_focus_mode(mode, args.profile)
                    ctl.focus_mode = cam.focus_mode(args.profile) or mode
                    say(f"focus {ctl.focus_mode}")
                ctl.do("focus", set_mode)
            elif c in ("[", "]"):
                speed = round(max(0.1, min(1.0, speed + (0.1 if c == "]" else -0.1))), 1)
                say(f"zoom speed {speed:.1f}", 1.5)
            elif c == "0":
                ctl.want_zoom = 0.0
                ctl.do("zoom", lambda cam: cam.zoom_absolute(0.0, which=args.profile))
                say("zoom: all the way out", 1.5)
            elif c and c in "123456789":
                def goto(cam, n=c):
                    p = cam.goto_preset(n, args.profile)
                    say(f"preset {p.token} '{p.name}'", 1.5)
                ctl.do("preset", goto)
            elif c == "p":
                store_next = True
            elif c == "c":
                if frame is not None:
                    say(f"saved {os.path.relpath(save_frame(frame), REPO)}")
                else:
                    say("no frame to save")
            elif c == " ":
                ctl.want_zoom = ctl.want_focus = 0.0

            # Released: no repeat for RELEASE_S.
            if ctl.want_zoom and now - last_zoom_key > RELEASE_S:
                ctl.want_zoom = 0.0
            if ctl.want_focus and now - last_focus_key > RELEASE_S:
                ctl.want_focus = 0.0

            if cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                print("quit: the window was closed", flush=True)
                break
    except KeyboardInterrupt:
        print("quit: Ctrl-C", flush=True)
    finally:
        ctl.want_zoom = ctl.want_focus = 0.0
        ctl.stop()
        ctl.halt()
        if stream:
            stream.stop()
        cv2.destroyAllWindows()
    # Not a normal return: the video thread may be blocked inside the decoder,
    # and interpreter shutdown cancelling it can abort. Everything is stopped.
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    sys.exit(main())
