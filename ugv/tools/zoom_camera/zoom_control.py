#!/usr/bin/env python3
"""The zoom camera's lens, driven by an operator's commands (the console, over ROS): hold-to-zoom, all the way
out, focus near / far, and the state to show. What ugv_camera's ipcam_node.py runs for a camera with `ptz: true`.

    session = OnvifSession("192.168.8.162")      one ONVIF login (the factory one: no password given), shared
                                                 with the video (its RTSP URL)
    ctl = ZoomControl(session, profile=1)
    ctl.start()
    ctl.command({"zoom": 0.5})     zoom in at half speed (-1 out .. +1 in), until the console stops repeating it
    ctl.command({"zoom": 0})       stop
    ctl.command({"wide": True})    all the way out
    ctl.command({"focus": -0.3})   focus nearer (+ farther); repeated like zoom; 0 stops
    ctl.command({"stop": True})    zoom and focus, both
    ctl.watched = True             someone looks: log in now (so the console can show why not), poll the position
    ctl.state()                    {"state", "ok", "error", "zoom", "moving", "wide", "focusing", "camera"}

A held button is a command the console repeats every ~0.2 s. Not repeated for DEADMAN_S (the console closed, the
link dropped) and the zoom stops; the camera stops by itself too, MOVE_TIMEOUT_S after the last ContinuousMove,
which is re-sent every KEEPALIVE_S while held. Focus has no camera-side timeout in ONVIF: the deadman is its stop.

Measured on the vehicle's zoom camera, 2026-12-09 (ONVIF_ICAMERA MCA52_AF, firmware V3.4.5.2, 192.168.8.162):
  * ContinuousMove and Stop work, and so does ContinuousMove's Timeout: a 1 s Timeout stopped it half-way.
  * One zoom speed, whatever is asked: 2 s at 0.25, 0.5 and 1.0 each went from wide to 10-11X.
  * A sweep wide -> tele takes ~5 s; the camera shows the zoom factor ("AF 13X") in the picture itself.
  * GetStatus reports no position (0, always) and AbsoluteMove drops the connection. So no positions are sent
    here at all, and "zoom" in the state is a number only for a camera whose reported position is seen to move.
  * Focus is MANUAL only over ONVIF (imaging Move, Continuous, speed 1..10). Far 2 s at 13X visibly defocused
    a subject a metre away; near brought it back. The camera autofocuses by itself ("AF" in the picture); a
    focus move switches it to manual ("MF") and the next zoom back to AF. SetImagingSettings AUTO is accepted
    and changes nothing.

Standard library only, with onvif_cam.py beside it: test_zoom_control.py drives it against test_onvif_cam.py's
fake camera, on the host's python3.
"""

from __future__ import annotations

import collections
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import onvif_cam  # noqa: E402

LOGIN_RETRY_S = 600.0    # a refused login is tried again only after this: cameras lock accounts after a few
RESYNC_S = 60.0          # a refused request re-reads the camera's clock, at most this often (see OnvifSession)
DEADMAN_S = 1.0          # a held zoom / focus not repeated for this long is stopped: the console went away
KEEPALIVE_S = 1.0        # a held zoom is re-sent this often, with ...
MOVE_TIMEOUT_S = 2.0     # ... this ContinuousMove Timeout, which the camera enforces itself
WIDE_S = 7.0             # "all the way out": full speed out for this long (a full sweep is ~5 s)
POLL_S = 0.5             # GetStatus (the position) while watched
NO_POSITION_POLLS = 6    # polls during a zoom with the position unchanged: the camera reports none; stop asking


class OnvifSession:
    """One camera's ONVIF login, shared by whoever needs it (the video's RTSP URL, the zoom).

    Found once and reused; requests go through call(). A refused login is not tried again for LOGIN_RETRY_S, by
    anyone: a camera may lock its account after a few. A request refused on a login that worked means, most
    likely, that the camera rebooted and its clock started over (the login's timestamps are in its clock): the
    clock is read again (at most every RESYNC_S) and the request sent once more; refused again, it is the login
    itself, held off as above. A camera that stops answering is dropped, and the next request finds it again.

    password None tries the cheap camera's factory passwords, '123456' then none (onvif_cam.DEFAULT_PASSWORDS);
    a string is the one password tried (a camera with a real password gets no guesses: it may lock its account).
    port 0 tries the usual ONVIF ports (onvif_cam.ONVIF_PORTS), and keeps the one that answers."""

    def __init__(self, host: str, port: int = 0, user: str = "", password: str | None = None, timeout: float = 4.0,
                 log=None, onvif=None, login_retry_s: float = LOGIN_RETRY_S, resync_s: float = RESYNC_S):
        self.oc = onvif or onvif_cam
        self.host, self.port, self.timeout = host, int(port or 0), timeout
        self.user = user or self.oc.DEFAULT_USER
        self.password = password
        self.log = log or (lambda _msg: None)
        self.login_retry_s, self.resync_s = login_retry_s, resync_s
        self._cam = None
        self._synced = -1e9                            # when the camera's clock was last read
        self._refused, self._refused_until = "", 0.0
        self._lock = threading.Lock()

    def get(self):
        """The logged-in camera. Raises onvif_cam.AuthError (also, without asking the camera, for LOGIN_RETRY_S
        after a refusal), Unreachable, or another OnvifError."""
        with self._lock:
            if self._cam is not None:
                return self._cam
            if time.monotonic() < self._refused_until:
                raise self.oc.AuthError(self._refused)
            try:
                cam = self.oc.OnvifCamera.connect(self.host, self.port or None, self.user, self.password,
                                                  self.timeout, log=self.log)
            except self.oc.AuthError as e:
                self._refuse_locked(str(e))
                raise
            self._cam, self._synced = cam, time.monotonic()   # connect() read the clock
            self.port = cam.port                              # next time, no port scan
            return cam

    def call(self, fn, cam=None):
        """fn(camera) on the logged-in camera (or on `cam`, the one the caller already has); what fn returns.
        Raises what get() and fn raise: AuthError, Unreachable, another OnvifError."""
        cam = cam or self.get()
        for again in (False, True):
            try:
                return fn(cam)
            except self.oc.AuthError as e:
                if not self._refused_request(cam, str(e)) or again:
                    raise
            except self.oc.Unreachable:
                self.drop(cam)
                raise
            cam = self.get()
        raise AssertionError("unreachable")

    def _refused_request(self, cam, why: str) -> bool:
        """A request on `cam` was refused its login. True: send it again (the camera's clock read again, or
        someone else logged in again meanwhile). False: held off like a refused login."""
        with self._lock:
            now = time.monotonic()
            if cam is not self._cam:
                return self._cam is not None or now >= self._refused_until
            if now - self._synced >= self.resync_s:
                self._synced = now
                try:
                    cam.sync_clock()
                except self.oc.OnvifError:
                    self._cam = None                   # the next get() logs in again, clock and all
                return True
            self._refuse_locked(why)
            return False

    def _refuse_locked(self, why: str) -> None:
        self._cam = None
        self._refused = f"{why} (next try in {self.login_retry_s / 60:.0f} min; fix the login and restart)"
        self._refused_until = time.monotonic() + self.login_retry_s

    def drop(self, cam=None) -> None:
        """Forget the login (if `cam` is given: only if it is still that one); the next get() logs in again."""
        with self._lock:
            if cam is None or cam is self._cam:
                self._cam = None


class ZoomControl(threading.Thread):
    """Every ONVIF request for the lens, on this one thread. command() and the watched flag only record what is
    wanted; this thread turns that into requests, in order, so a slow camera never blocks the caller."""

    def __init__(self, session: OnvifSession, profile: int | str = 1, log=None, *, warn=None,
                 deadman_s: float = DEADMAN_S, keepalive_s: float = KEEPALIVE_S, move_timeout_s: float = MOVE_TIMEOUT_S,
                 wide_s: float = WIDE_S, poll_s: float = POLL_S):
        super().__init__(daemon=True, name="zoom")
        self.session, self.profile = session, profile
        self.oc = session.oc
        self.log = log or (lambda _msg: None)
        self.warn = warn or self.log                   # what went wrong; log: the rest
        self.deadman_s, self.keepalive_s, self.move_timeout_s = deadman_s, keepalive_s, move_timeout_s
        self.wide_s, self.poll_s = wide_s, poll_s
        self.watched = False
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._halt = threading.Event()
        # wanted, as the console last said it, and when
        self._zoom, self._zoom_t = 0.0, -1e9
        self._focus, self._focus_t = 0.0, -1e9
        self._wide_until = 0.0
        # sent to the camera
        self._sent_zoom, self._sent_zoom_t, self._sent_focus = 0.0, -1e9, 0.0
        # the camera's position, if it reports one that moves
        self._positions: set = set()
        self._still_polls = 0
        self._no_position = False
        self._polled = -1e9
        self._retry_at, self._backoff = 0.0, 2.0
        self._said: collections.deque = collections.deque(maxlen=1)
        self._st = {"state": "idle", "error": "", "zoom": None, "camera": session.host}

    # ── the caller's side ──────────────────────────────────────────────────────────
    def command(self, cmd: dict) -> str:
        """One operator command (the module doc). '' if understood, else what was wrong with it."""
        if not isinstance(cmd, dict):
            return "a command is a JSON object"
        try:
            zoom = _unit(cmd["zoom"]) if "zoom" in cmd else None
            focus = _unit(cmd["focus"]) if "focus" in cmd else None
        except (TypeError, ValueError):
            return f"zoom and focus are numbers -1..1: {cmd}"
        if zoom is None and focus is None and not cmd.get("wide") and not cmd.get("stop"):
            return f"nothing to do in {cmd}: zoom, focus, wide or stop"
        now = time.monotonic()
        with self._lock:
            if cmd.get("stop"):
                self._zoom, self._focus, self._wide_until = 0.0, 0.0, 0.0
                self._zoom_t = self._focus_t = now
            if cmd.get("wide"):
                self._zoom, self._zoom_t, self._wide_until = 0.0, now, now + self.wide_s
            if zoom is not None:                       # any zoom ends "all the way out"
                self._zoom, self._zoom_t, self._wide_until = zoom, now, 0.0
            if focus is not None:
                self._focus, self._focus_t = focus, now
        self._wake.set()
        return ""

    def state(self) -> dict:
        with self._lock:
            st = dict(self._st)
            now = time.monotonic()
            wide = now < self._wide_until
            st["moving"] = "out" if self._sent_zoom < 0 else "in" if self._sent_zoom > 0 else ""
            st["wide"] = wide
            st["focusing"] = "far" if self._sent_focus > 0 else "near" if self._sent_focus < 0 else ""
        st["ok"] = st["state"] == "ready" and not st["error"]
        return st

    def stop(self) -> None:
        """End the thread, and stop the lens if it was moving: on the way out."""
        self._halt.set()
        self._wake.set()
        if self.is_alive():
            self.join(timeout=self.session.timeout * 2 + 1)
        if (self._sent_zoom or self._sent_focus) and self._st["state"] == "ready":   # not a wait on a lost one
            try:
                if self._sent_zoom:
                    self.session.call(lambda c: c.stop(self.profile))
                if self._sent_focus:
                    self.session.call(lambda c: c.focus_stop(self.profile))
            except self.oc.OnvifError:
                pass                                   # its own Timeout stops the zoom
        self._sent_zoom = self._sent_focus = 0.0

    # ── this thread ────────────────────────────────────────────────────────────────
    def run(self) -> None:
        while not self._halt.is_set():
            self._wake.wait(0.05)
            self._wake.clear()
            if self._halt.is_set():
                break
            now = time.monotonic()
            zoom, focus = self._wanted(now)
            busy = zoom or focus or self._sent_zoom or self._sent_focus
            if not (busy or self.watched):
                continue
            cam = self._camera(now)
            if cam is None:
                # Nothing can be sent now. What was sent stays recorded, so a focus that was running still gets
                # its stop when the camera is back (a zoom stops itself: the Timeout).
                continue
            if self._drive(cam, now, zoom, focus) and self.watched and not self._no_position \
                    and now - self._polled >= self.poll_s:
                self._polled = now
                self._poll(cam)

    def _wanted(self, now: float) -> tuple[float, float]:
        with self._lock:
            if now < self._wide_until:
                zoom = -1.0
            elif self._zoom and now - self._zoom_t >= self.deadman_s:
                self.warn(f"zoom: no word from the console for {self.deadman_s:.0f} s mid-zoom: stopped")
                self._zoom = zoom = 0.0
            else:
                zoom = self._zoom
            if self._focus and now - self._focus_t >= self.deadman_s:
                self.warn(f"focus: no word from the console for {self.deadman_s:.0f} s mid-focus: stopped")
                self._focus = 0.0
            return zoom, self._focus

    def _camera(self, now: float):
        if now < self._retry_at:
            return None
        try:
            cam = self.session.get()
        except self.oc.AuthError as e:
            self._fail("login refused", str(e))
            self._retry_at = now + 5.0                 # the session itself holds the camera off for longer
            return None
        except self.oc.OnvifError as e:
            self._fail("unreachable" if isinstance(e, self.oc.Unreachable) else "no ONVIF", str(e))
            self._retry_at, self._backoff = now + self._backoff, min(self._backoff * 2, 30.0)
            return None
        self._backoff = 2.0
        if self._st["state"] != "ready":
            self._set(state="ready", error="")
            self.log(f"zoom: {self.session.host} ready")
        return cam

    def _drive(self, cam, now: float, zoom: float, focus: float) -> bool:
        """Send what changed. False: the camera was lost on the way (what was not sent is sent when it is back)."""
        if zoom != self._sent_zoom or (zoom and now - self._sent_zoom_t >= self.keepalive_s):
            if zoom:
                done = self._call("zoom", lambda c: c.zoom_continuous(zoom, self.move_timeout_s, self.profile), cam)
            else:
                done = self._call("zoom", lambda c: c.stop(self.profile), cam)
            if done is None:
                return False
            # Recorded even when refused: a held button must not turn into a request every 50 ms.
            self._sent_zoom, self._sent_zoom_t = zoom, now
        if focus != self._sent_focus:
            if focus:
                done = self._call("focus", lambda c: c.focus_continuous(focus, self.profile), cam)
            else:
                done = self._call("focus", lambda c: c.focus_stop(self.profile), cam)
            if done is None:
                return False
            self._sent_focus = focus
        return True

    def _poll(self, cam) -> None:
        try:
            st = self.session.call(lambda c: c.status(self.profile), cam)
        except (self.oc.AuthError, self.oc.Unreachable) as e:
            self._fail("login refused" if isinstance(e, self.oc.AuthError) else "unreachable", str(e))
            return
        except self.oc.OnvifError:
            self._no_position = True                   # no GetStatus: no gauge, nothing else lost
            return
        if st.zoom_raw is None:
            self._no_position = True
            return
        raw = round(st.zoom_raw, 4)
        if self._sent_zoom and raw in self._positions:
            self._still_polls += 1
            if len(self._positions) <= 1 and self._still_polls >= NO_POSITION_POLLS:
                self._no_position = True               # zoomed for seconds, and the number never moved
                self.log("zoom: the camera reports no zoom position; no gauge")
        self._positions.add(raw)
        self._set(zoom=round(st.zoom, 3) if len(self._positions) > 1 and st.zoom is not None else None)

    def _call(self, what: str, fn, cam) -> bool | None:
        """fn(camera). True: done. False: the camera said no (a fault; the state's error says what). None: the
        camera is lost, unreachable or its login refused (the state says which; the session has dropped it)."""
        try:
            self.session.call(fn, cam)
        except (self.oc.AuthError, self.oc.Unreachable) as e:
            self._fail("login refused" if isinstance(e, self.oc.AuthError) else "unreachable", str(e))
            return None
        except self.oc.OnvifError as e:
            self._set(error=f"{what}: {e}")
            self._say(f"{what}: the camera refused: {e}")
            return False
        with self._lock:
            if self._st["error"].startswith(what + ":"):
                self._st["error"] = ""
        return True

    def _fail(self, state: str, why: str) -> None:
        self._set(state=state, error=why)
        self._say(f"zoom: {state}: {why}")

    def _set(self, **kw) -> None:
        with self._lock:
            self._st.update(kw)

    def _say(self, text: str) -> None:
        """What went wrong: once per distinct reason, not once per retry."""
        if not self._said or self._said[0] != text:
            self._said.append(text)
            self.warn(text)


def _unit(v) -> float:
    v = float(v)
    if v != v:                                         # NaN
        raise ValueError("NaN")
    return max(-1.0, min(1.0, v))
