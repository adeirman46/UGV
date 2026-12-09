#!/usr/bin/env python3
"""Pindad UGV — Ground Control (Qt window around web/: HTML / CSS / JS, as the Pindad UGV - UAV cockpit).

The page (web/index.html + app.js) does the work: it talks to the vehicle's DGX over rosbridge
(ws://<vehicle>:9090) by itself. This window adds what a web page cannot do, as a WebChannel object "gcs":

    gateway(host, provider)   the vehicle's 4G / Starlink switch: UDP 5005, ugv/tools/network/gateway_switcher.py
    gatewayStatus(host)       ask it which one is in use; its answers (to both) come back as net(json)
    pad(json)                 a USB gamepad or the RC transmitter itself (/dev/input/js*), as the remote's
                              channels: {"steer", "thr", "rotate"} -1..1, "gear" / "shift", "gone"
    config()                  --host / --port / --camera-topic / --gateway-host from the command line
    saveHost(host)            the last address, for the next start

Started by scripts/run/operate/gcs.sh, which also sets up its Python environment (.venv here) and starts the
vehicle side (drive, missions, rosbridge) on this machine:
    ./scripts/run/operate/gcs.sh                                   the vehicle + this console
    ./scripts/run/operate/gcs.sh --host 100.65.48.79 --fullscreen  this console only, for a vehicle elsewhere
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import socket
import sys

from PySide6.QtCore import (QFile, QIODevice, QObject, QSettings, QSocketNotifier, QStandardPaths, QTimer, QUrl,
                            Signal, Slot)
from PySide6.QtGui import QColor, QKeySequence, QShortcut
from PySide6.QtWebChannel import QWebChannel
from PySide6.QtWebEngineCore import QWebEnginePage, QWebEngineProfile, QWebEngineScript, QWebEngineSettings
from PySide6.QtWebEngineWidgets import QWebEngineView  # before QApplication exists
from PySide6.QtWidgets import QApplication

import shiboken6

import gamepad as gp

HERE = os.path.dirname(os.path.abspath(__file__))


class Bridge(QObject):
    """The page's "gcs" object."""

    pad = Signal(str)                   # JSON: the remote's channels from a gamepad / the transmitter (see main())
    net = Signal(str)                   # JSON: the gateway switcher's answer, {"ok", "provider", "manual", "health", ...}

    def __init__(self, args, settings: QSettings):
        super().__init__()
        self.args, self.settings = args, settings
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.setblocking(False)
        self._addr: dict[str, tuple] = {}
        # Its answers come back to this socket; read them in Qt's own loop.
        self._rx = QSocketNotifier(self.udp.fileno(), QSocketNotifier.Type.Read, self)
        self._rx.activated.connect(self._read)

    def _read(self, *_a) -> None:
        while True:
            try:
                data, _src = self.udp.recvfrom(4096)
            except BlockingIOError:
                return
            except OSError:             # an ICMP "port unreachable" from an earlier send: nobody listens there
                return
            try:
                if isinstance(json.loads(data), dict):
                    self.net.emit(data.decode())
            except (UnicodeDecodeError, ValueError):
                pass

    def _send(self, host: str, msg: dict) -> str:
        """'' if sent, else why not."""
        host = self.args.gateway_host or host
        try:
            if host not in self._addr:
                self._addr[host] = socket.getaddrinfo(host, self.args.gateway_port, socket.AF_INET, socket.SOCK_DGRAM)[0][4]
            self.udp.sendto(json.dumps(msg).encode(), self._addr[host])
            return ""
        except OSError as e:
            self._addr.pop(host, None)
            return f"Network switch not reached: {e}"

    @Slot(result=str)
    def config(self) -> str:
        a = self.args
        return json.dumps({"host": a.host or str(self.settings.value("host", "")), "port": a.port,
                           "camera_topic": a.camera_topic, "connect": True, "mode": a.mode or ""})

    @Slot(str)
    def saveHost(self, host: str) -> None:
        self.settings.setValue("host", host)

    @Slot(str, str, result=str)
    def gateway(self, host: str, provider: str) -> str:
        """'' if sent, else why not. The switcher's answer comes as net()."""
        if provider not in ("4g", "starlink"):
            return f"unknown network {provider}"
        return self._send(host, {"action": "switch_gateway", "provider": provider})

    @Slot(str, result=str)
    def gatewayStatus(self, host: str) -> str:
        return self._send(host, {"action": "status"})


class Page(QWebEnginePage):
    """Prints the page's JavaScript warnings and errors to the terminal: a broken page must not fail silently."""

    def javaScriptConsoleMessage(self, level, message, line, source):
        if level != QWebEnginePage.JavaScriptConsoleMessageLevel.InfoMessageLevel:
            print(f"[page] {os.path.basename(source)}:{line}: {message}", file=sys.stderr, flush=True)


def _script(name: str, source: str) -> QWebEngineScript:
    s = QWebEngineScript()
    s.setName(name)
    s.setSourceCode(source)
    s.setInjectionPoint(QWebEngineScript.InjectionPoint.DocumentCreation)
    s.setWorldId(QWebEngineScript.ScriptWorldId.MainWorld)
    s.setRunsOnSubFrames(False)
    return s


def main() -> int:
    ap = argparse.ArgumentParser(description="Pindad UGV ground control")
    ap.add_argument("--host", help="the vehicle's address (default: the last one used)")
    ap.add_argument("--port", type=int, default=9090, help="rosbridge on the vehicle")
    ap.add_argument("--camera-topic", default="/ugv/cam/front/image_raw/compressed",
                    help="the IMX900 (autonomy) camera, the IMX900 button; FRONT, REAR and ZOOM are the IP cameras")
    ap.add_argument("--gateway-host", default="", help="the 4G / Starlink switcher's machine (default: the vehicle's)")
    ap.add_argument("--gateway-port", type=int, default=5005)
    ap.add_argument("--video-path", help=argparse.SUPPRESS)    # the old CCTV iframe: the IP cameras come over rosbridge now
    ap.add_argument("--joystick", metavar="DEV", help="gamepad, e.g. /dev/input/js0 (default: auto)")
    ap.add_argument("--mode", choices=("teleop", "auto"), help="open in this mode (default: the last one used)")
    ap.add_argument("--fullscreen", action="store_true")
    ap.add_argument("--screenshot", metavar="PNG", help="save a screenshot and quit (docs, tests)")
    ap.add_argument("--screenshot-delay", type=float, default=6.0, metavar="S")
    ap.add_argument("--size", default="1680x980", help="window size with --screenshot, e.g. 1366x768")
    ap.add_argument("--connect", action="store_true", help="(kept for the old command line; it always connects)")
    args, qt_args = ap.parse_known_args()

    QApplication.setOrganizationName("PindadUGV")
    QApplication.setApplicationName("gcs")
    app = QApplication([sys.argv[0], *qt_args])
    settings = QSettings()

    # A named profile keeps the page's settings (localStorage) and map tiles between runs.
    profile = QWebEngineProfile("pindad-gcs", app)
    data = QStandardPaths.writableLocation(QStandardPaths.StandardLocation.AppDataLocation)
    profile.setPersistentStoragePath(os.path.join(data, "web"))
    profile.setCachePath(os.path.join(data, "web-cache"))
    page = Page(profile, app)
    page.setBackgroundColor(QColor("#06090e"))
    st = page.settings()
    st.setAttribute(QWebEngineSettings.WebAttribute.LocalContentCanAccessRemoteUrls, True)
    st.setAttribute(QWebEngineSettings.WebAttribute.LocalContentCanAccessFileUrls, True)
    st.setAttribute(QWebEngineSettings.WebAttribute.PlaybackRequiresUserGesture, False)

    f = QFile(":/qtwebchannel/qwebchannel.js")
    f.open(QIODevice.OpenModeFlag.ReadOnly)
    page.scripts().insert(_script("qwebchannel", bytes(f.readAll()).decode()))
    f.close()
    bridge = Bridge(args, settings)
    channel = QWebChannel(page)
    channel.registerObject("gcs", bridge)
    page.setWebChannel(channel)

    view = QWebEngineView()
    view.setPage(page)
    view.setWindowTitle("Pindad UGV — Ground Control")
    view.setMinimumSize(1100, 640)
    view.load(QUrl.fromLocalFile(os.path.join(HERE, "web", "index.html")))
    QShortcut(QKeySequence("F11"), view,
              activated=lambda: view.showMaximized() if view.isFullScreen() else view.showFullScreen())
    QShortcut(QKeySequence("Ctrl+Q"), view, activated=view.close)

    # A joystick on this machine, as the remote's channels (the ones sbus_to_uart reads from the radio).
    #   The transmitter itself (TX16S / EdgeTX USB joystick): CH1..CH8 on X Y Z RX RY RZ THROTTLE RUDDER, as the old
    #   app maps them: CH1 steering, CH2 throttle (CH3: the rotation speed, the same stick in N), CH4 rotate, CH7 the
    #   gear switch (1000 us D, 1500 N, 2000 R).
    #   A gamepad: right stick throttle (up) and steering, left stick rotate (left / right), D-pad up / down = gear.
    joy = gp.LinuxJoystick(args.joystick)
    dev = {"rc": False, "hat": 0}

    def on_connected(_path: str, name: str) -> None:
        dev["rc"] = any(n in name.lower() for n in gp.PREFERRED_NAMES)

    def on_axes(axes: dict) -> None:
        a = lambda code: float(axes.get(code, 0.0))  # noqa: E731
        dead = lambda v: 0.0 if abs(v) < 0.06 else round(v, 3)  # noqa: E731
        if dev["rc"]:
            ch7 = a(gp.ABS_THROTTLE)
            up = a(gp.ABS_Y) if abs(a(gp.ABS_Y)) >= abs(a(gp.ABS_Z)) else a(gp.ABS_Z)
            msg = {"steer": dead(a(gp.ABS_X)), "thr": dead(up), "rotate": dead(a(gp.ABS_RX)),
                   "gear": "D" if ch7 < -0.5 else "R" if ch7 > 0.5 else "N"}
        else:
            msg = {"steer": dead(a(gp.ABS_RX)), "thr": dead(-a(gp.ABS_RY)), "rotate": dead(a(gp.ABS_X))}
            hat = round(a(gp.ABS_HAT0Y))
            if hat != dev["hat"]:
                dev["hat"] = hat
                if hat:
                    msg["shift"] = "up" if hat < 0 else "down"
        bridge.pad.emit(json.dumps(msg))

    joy.connected.connect(on_connected)
    joy.disconnected.connect(lambda _path: bridge.pad.emit('{"gone": true}'))
    joy.axes_changed.connect(on_axes)
    joy.start()

    if args.fullscreen:
        view.showFullScreen()
    elif args.screenshot:
        w, h = (int(x) for x in args.size.split("x"))
        view.resize(w, h)
        view.show()
        QTimer.singleShot(int(args.screenshot_delay * 1000), lambda: (view.grab().save(args.screenshot), app.quit()))
    else:
        view.resize(1680, 980)
        view.showMaximized()

    def stop(*_a):
        view.close()
        app.quit()
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    wake = QTimer()
    wake.timeout.connect(lambda: None)
    wake.start(200)
    rc = app.exec()
    joy.stop()
    view.setPage(None)          # the page goes before its profile, or Qt WebEngine complains on exit
    shiboken6.delete(page)
    return rc


if __name__ == "__main__":
    sys.exit(main())
