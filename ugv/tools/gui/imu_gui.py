#!/usr/bin/env python3
"""The IMU, as an attitude display.

    ./scripts/run/module/imu.sh

An artificial horizon driven by the module's own quaternion, a heading rose, and
the three checks that say whether the attitude can be believed at all.

Subscribes to /ugv/imu/data and /ugv/odom/fused, which the board publishes
itself over micro-ROS. The agent must be running:

    ./scripts/run/module/uros.sh

THE TEN-SECOND CHECK: start this and turn the module in your hand. The horizon
must follow, immediately and in the right direction. If it does, the wiring, the
baud rate, the framing, the scale factors and the module's internal fusion are
all correct — which is what has to be true before the IMU is worth fusing with
anything.
"""

import math
import os
import signal
import sys

from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import (QBrush, QColor, QFont, QLinearGradient, QPainter,
                         QPainterPath, QPen, QPolygonF)
from PyQt5.QtWidgets import (QApplication, QGridLayout, QHBoxLayout, QLabel,
                             QVBoxLayout, QWidget)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from ugvlib import stream  # noqa: E402
import scene3d  # noqa: E402

# Same palette as the rest of the fleet's tooling.
BG = QColor(17, 21, 29)
PANEL = QColor(24, 29, 40)
INK = QColor(226, 232, 240)
MUTED = QColor(129, 143, 165)
GRID = QColor(58, 70, 92)
SKY = QColor(58, 122, 190)
GROUND = QColor(122, 86, 52)
GOOD = QColor(74, 222, 128)
WARN = QColor(250, 204, 21)
BAD = QColor(248, 113, 113)
AXIS_X = QColor(239, 68, 68)
AXIS_Y = QColor(34, 197, 94)
AXIS_Z = QColor(59, 130, 246)


def _fix_qt_plugin_path():
    """Stop cv2's bundled Qt from shadowing PyQt5's.

    `pip install opencv-python` ships its own Qt plugins and points
    QT_QPA_PLATFORM_PLUGIN_PATH at them on import. That set is incomplete, so
    PyQt5 then cannot start at all:

        qt.qpa.plugin: Could not load the Qt platform plugin "xcb" in
        ".../cv2/qt/plugins"

    It does not happen with a distro cv2, which is why this only appears inside
    the container. Point the variable back at the plugins that belong to the Qt
    actually being used.
    """
    try:
        import PyQt5
        plugins = os.path.join(os.path.dirname(PyQt5.__file__), "Qt5", "plugins")
        if os.path.isdir(plugins):
            os.environ["QT_QPA_PLATFORM_PLUGIN_PATH"] = plugins
        else:
            os.environ.pop("QT_QPA_PLATFORM_PLUGIN_PATH", None)
    except Exception:                            # noqa: BLE001
        os.environ.pop("QT_QPA_PLATFORM_PLUGIN_PATH", None)


class SceneWidget(QWidget):
    """The aircraft, in three dimensions, turning with the sensor.

    The centrepiece — and it is a MODEL rather than an instrument on purpose.
    An artificial horizon tells you roll and pitch; a body you can orbit tells
    you which way the sensor thinks is forward, which is the thing that is
    actually wrong when an IMU is mounted the other way round.

    Drag to orbit, wheel to zoom, V resets the view.
    """

    def __init__(self):
        super().__init__()
        self.model = scene3d.make_aircraft()
        self.renderer = scene3d.Renderer()
        self.q = (1.0, 0.0, 0.0, 0.0)
        self.live = False
        self._drag = None
        self.setMinimumSize(420, 380)
        self.setFocusPolicy(Qt.StrongFocus)

    def set_orientation(self, qw, qx, qy, qz):
        self.q = (qw, qx, qy, qz)
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setRenderHint(QPainter.TextAntialiasing)

        grad = QLinearGradient(0, 0, 0, self.height())
        grad.setColorAt(0.0, QColor(23, 29, 41))
        grad.setColorAt(1.0, QColor(12, 15, 22))
        p.fillRect(self.rect(), QBrush(grad))

        r = self.renderer
        r.set_viewport(QRectF(self.rect()))
        r.draw_grid(p, scene3d.GRID, QColor(96, 116, 152))
        r.draw_shadow(p, self.model, self.q)
        r.draw_mesh(p, self.model, self.q)
        r.draw_axes(p, self.q)

        p.setFont(QFont("DejaVu Sans", 9))
        p.setPen(QPen(MUTED, 1))
        p.drawText(self.rect().adjusted(12, 0, -12, -10),
                   Qt.AlignBottom | Qt.AlignLeft,
                   "drag to orbit · wheel to zoom · V resets the view")
        if not self.live:
            p.setPen(QPen(BAD, 1))
            p.drawText(self.rect().adjusted(12, 10, -12, 0),
                       Qt.AlignTop | Qt.AlignLeft,
                       "no data — the model is not moving")

    def mousePressEvent(self, e):
        self._drag = e.pos()

    def mouseMoveEvent(self, e):
        if self._drag is None:
            return
        d = e.pos() - self._drag
        self._drag = e.pos()
        self.renderer.orbit(-d.x() * 0.4, d.y() * 0.35)
        self.update()

    def mouseReleaseEvent(self, _):
        self._drag = None

    def wheelEvent(self, e):
        self.renderer.zoom(0.9 if e.angleDelta().y() > 0 else 1.111)
        self.update()

    def keyPressEvent(self, e):
        if e.key() == Qt.Key_V:
            self.renderer.reset_camera()
            self.update()


class AttitudeIndicator(QWidget):
    """Artificial horizon: pitch and roll, drawn the way an aircraft draws them.

    The instrument moves, not the aeroplane. The wings stay level in the middle
    of the widget and the world rotates behind them — that is the convention
    every pilot already reads, and inverting it makes a display that is correct
    and still misleading.
    """

    def __init__(self):
        super().__init__()
        self.roll = 0.0     # radians
        self.pitch = 0.0
        self.setMinimumSize(150, 150)

    def set_attitude(self, roll, pitch):
        self.roll, self.pitch = roll, pitch
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)

        w, h = self.width(), self.height()
        cx, cy = w / 2.0, h / 2.0
        r = min(w, h) / 2.0 - 8

        p.fillRect(self.rect(), BG)

        # Clip to the instrument's circular face, so the rotating world cannot
        # spill over the bezel.
        face = QPainterPath()
        face.addEllipse(QPointF(cx, cy), r, r)
        p.save()
        p.setClipPath(face)

        # Degrees of pitch per pixel. 5 degrees to a tenth of the radius is the
        # usual scaling and keeps 30 degrees of pitch on the face.
        px_per_deg = r / 50.0

        p.translate(cx, cy)
        p.rotate(-math.degrees(self.roll))
        p.translate(0, math.degrees(self.pitch) * px_per_deg)

        big = r * 3
        sky_grad = QLinearGradient(0, -big, 0, 0)
        sky_grad.setColorAt(0.0, SKY.darker(150))
        sky_grad.setColorAt(1.0, SKY.lighter(115))
        p.fillRect(QRectF(-big, -big, big * 2, big), QBrush(sky_grad))

        gnd_grad = QLinearGradient(0, 0, 0, big)
        gnd_grad.setColorAt(0.0, GROUND.lighter(115))
        gnd_grad.setColorAt(1.0, GROUND.darker(150))
        p.fillRect(QRectF(-big, 0, big * 2, big), QBrush(gnd_grad))

        p.setPen(QPen(INK, 2))
        p.drawLine(int(-big), 0, int(big), 0)

        # Pitch ladder. Long rungs every 10, short every 5, numbered on the tens
        # — the same asymmetry an instrument uses so the eye can count without
        # reading.
        p.setFont(QFont("DejaVu Sans", max(7, int(r / 22))))
        for deg in range(-90, 91, 5):
            if deg == 0:
                continue
            y = -deg * px_per_deg
            if abs(y) > big:
                continue
            half = r * (0.30 if deg % 10 == 0 else 0.15)
            p.setPen(QPen(INK, 1.6 if deg % 10 == 0 else 1.0))
            p.drawLine(int(-half), int(y), int(half), int(y))
            if deg % 10 == 0:
                p.setPen(QPen(INK, 1))
                label = str(abs(deg))
                p.drawText(QRectF(-half - 42, y - 10, 36, 20),
                           Qt.AlignRight | Qt.AlignVCenter, label)
                p.drawText(QRectF(half + 6, y - 10, 36, 20),
                           Qt.AlignLeft | Qt.AlignVCenter, label)
        p.restore()

        # Roll scale on the bezel, fixed, with a pointer that moves with it.
        p.save()
        p.translate(cx, cy)
        p.setPen(QPen(INK, 2))
        for deg in (-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60):
            p.save()
            p.rotate(deg)
            length = r * (0.10 if deg % 30 == 0 else 0.06)
            p.drawLine(0, int(-r), 0, int(-r + length))
            p.restore()

        # The roll pointer: a triangle at the top that rotates with the horizon.
        p.save()
        p.rotate(-math.degrees(self.roll))
        tri = QPolygonF([QPointF(0, -r + 2),
                         QPointF(-r * 0.05, -r + r * 0.13),
                         QPointF(r * 0.05, -r + r * 0.13)])
        p.setBrush(QBrush(WARN))
        p.setPen(Qt.NoPen)
        p.drawPolygon(tri)
        p.restore()

        # The aircraft symbol. FIXED — it is the reference the world moves behind.
        p.setPen(QPen(WARN, 3))
        p.setBrush(Qt.NoBrush)
        wing = r * 0.42
        p.drawLine(int(-wing), 0, int(-wing * 0.30), 0)
        p.drawLine(int(wing * 0.30), 0, int(wing), 0)
        p.drawLine(int(-wing * 0.30), 0, 0, int(r * 0.09))
        p.drawLine(int(wing * 0.30), 0, 0, int(r * 0.09))
        p.setBrush(QBrush(WARN))
        p.drawEllipse(QPointF(0, 0), 3, 3)
        p.restore()

        p.setPen(QPen(GRID, 3))
        p.setBrush(Qt.NoBrush)
        p.drawEllipse(QPointF(cx, cy), r, r)

        # No numeric caption. Roll and pitch are already Readouts above, and a
        # second copy here only overlapped the bezel at this size.


class HeadingRose(QWidget):
    """A compass card. The card turns; the lubber line does not."""

    def __init__(self):
        super().__init__()
        self.heading = 0.0     # radians
        self.setMinimumSize(150, 150)

    def set_heading(self, heading):
        self.heading = heading
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        cx, cy = w / 2.0, h / 2.0
        r = min(w, h) / 2.0 - 8

        p.fillRect(self.rect(), BG)
        p.setBrush(QBrush(PANEL))
        p.setPen(QPen(GRID, 2))
        p.drawEllipse(QPointF(cx, cy), r, r)

        p.save()
        p.translate(cx, cy)
        p.rotate(-math.degrees(self.heading))
        p.setFont(QFont("DejaVu Sans", max(8, int(r / 12)), QFont.Bold))
        for deg in range(0, 360, 10):
            p.save()
            p.rotate(deg)
            major = deg % 90 == 0
            p.setPen(QPen(INK if major else MUTED, 2.0 if major else 1.0))
            p.drawLine(0, int(-r), 0, int(-r + (r * 0.13 if major else r * 0.07)))
            if major:
                p.setPen(QPen(INK, 1))
                letter = {0: "N", 90: "E", 180: "S", 270: "W"}[deg]
                p.drawText(QRectF(-14, -r + r * 0.16, 28, 22),
                           Qt.AlignCenter, letter)
            p.restore()
        p.restore()

        # The lubber line: fixed at the top, the direction the vehicle points.
        p.setPen(Qt.NoPen)
        p.setBrush(QBrush(WARN))
        p.drawPolygon(QPolygonF([QPointF(cx, cy - r + 2),
                                 QPointF(cx - 8, cy - r + 20),
                                 QPointF(cx + 8, cy - r + 20)]))

        p.setPen(QPen(INK, 1))
        p.setFont(QFont("DejaVu Sans", max(11, int(r / 7)), QFont.Bold))
        p.drawText(QRectF(cx - 60, cy - 14, 120, 28), Qt.AlignCenter,
                   f"{(math.degrees(self.heading) % 360):05.1f}°")


class Bars(QWidget):
    """Three signed bars, one per axis. For gyro and for acceleration.

    A bar rather than a number, because the question these answer is "is it
    moving, and which way" — a shape question that a row of digits answers
    slowly and a bar answers instantly.
    """

    def __init__(self, title, unit, full_scale):
        super().__init__()
        self.title = title
        self.unit = unit
        self.full_scale = full_scale
        self.values = (0.0, 0.0, 0.0)
        self.setMinimumHeight(110)

    def set_values(self, x, y, z):
        self.values = (x, y, z)
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), PANEL)

        w, h = self.width(), self.height()
        p.setPen(QPen(MUTED, 1))
        p.setFont(QFont("DejaVu Sans", 9))
        p.drawText(QRectF(8, 4, w - 16, 16), Qt.AlignLeft,
                   f"{self.title}  ({self.unit})")

        top = 24
        row = (h - top - 6) / 3.0
        mid = w / 2.0
        for i, (val, colour, name) in enumerate(
                zip(self.values, (AXIS_X, AXIS_Y, AXIS_Z), "xyz")):
            y = top + i * row
            p.setPen(QPen(GRID, 1))
            p.drawLine(int(mid), int(y + 2), int(mid), int(y + row - 4))

            frac = max(-1.0, min(1.0, val / self.full_scale))
            bar_w = frac * (mid - 60)
            p.setPen(Qt.NoPen)
            p.setBrush(QBrush(colour))
            rect = QRectF(mid, y + 4, bar_w, row - 10) if bar_w >= 0 \
                else QRectF(mid + bar_w, y + 4, -bar_w, row - 10)
            p.drawRect(rect)

            p.setPen(QPen(MUTED, 1))
            p.drawText(QRectF(4, y, 16, row - 4), Qt.AlignVCenter, name)
            p.setPen(QPen(INK, 1))
            p.drawText(QRectF(w - 66, y, 60, row - 4),
                       Qt.AlignRight | Qt.AlignVCenter, f"{val:+7.3f}")


class Readout(QLabel):
    def __init__(self, label):
        super().__init__()
        self.label = label
        self.setTextFormat(Qt.RichText)
        self.set("—", MUTED)

    def set(self, value, colour=INK):
        self.setText(
            f'<span style="color:#818fa5;font-size:10pt">{self.label}</span><br>'
            f'<span style="color:{colour.name()};font-size:15pt;'
            f'font-weight:600">{value}</span>')


class ImuWindow(QWidget):
    """The same layout as VisionPilot's viewer: the model on the left, the
    instruments and numbers in a sidebar on the right."""

    def __init__(self):
        super().__init__()
        self.setWindowTitle("UGV — IMU, live attitude")
        self.resize(1120, 700)
        self.setStyleSheet(f"background:{BG.name()};")

        self.reader = stream.BoardReader("ugv_imu_gui")
        self.reader.start()

        self.scene = SceneWidget()
        self.horizon = AttitudeIndicator()
        self.rose = HeadingRose()
        self.gyro = Bars("angular rate", "°/s", 180.0)
        self.accel = Bars("acceleration", "m/s²", 12.0)

        self.status = QLabel()
        self.status.setStyleSheet(
            f"background:{PANEL.name()};color:{INK.name()};"
            "padding:7px 10px;font-size:11pt;border-radius:3px;")
        self.status.setTextFormat(Qt.RichText)

        self.r_roll = Readout("roll")
        self.r_pitch = Readout("pitch")
        self.r_yaw = Readout("heading")
        self.r_rate = Readout("rate")
        self.r_gravity = Readout("gravity |a|")
        self.r_filter = Readout("filter")

        angles = QGridLayout()
        angles.setSpacing(6)
        for i, wdg in enumerate((self.r_roll, self.r_pitch, self.r_yaw)):
            angles.addWidget(wdg, 0, i)
        for i, wdg in enumerate((self.r_rate, self.r_gravity, self.r_filter)):
            angles.addWidget(wdg, 1, i)

        # The two round instruments side by side, the way the reference viewer
        # has them: the model is the subject, these are the corroboration.
        instruments = QHBoxLayout()
        instruments.addWidget(self.horizon)
        instruments.addWidget(self.rose)

        side = QVBoxLayout()
        side.addWidget(self.status)
        side.addLayout(angles)
        side.addLayout(instruments)
        side.addWidget(self.gyro)
        side.addWidget(self.accel)

        sidebar = QWidget()
        sidebar.setLayout(side)
        sidebar.setFixedWidth(430)

        panes = QHBoxLayout()
        panes.addWidget(self.scene, 1)
        panes.addWidget(sidebar, 0)

        self.hint = QLabel("turn the module in your hand — the model must follow")
        self.hint.setStyleSheet(
            f"color:{MUTED.name()};font-size:10pt;padding:4px 10px;")

        root = QVBoxLayout(self)
        root.setContentsMargins(8, 8, 8, 4)
        root.addLayout(panes, 1)
        root.addWidget(self.hint)

        timer = QTimer(self)
        timer.timeout.connect(self.refresh)
        timer.start(33)          # 30 fps: smooth, and invisible in top

    def refresh(self):
        imu, _gns, fus, sta = self.reader.snapshot()

        if self.reader.silent_for() > 2.0:
            self.scene.live = False
            self.scene.update()
            self.status.setText(
                '<span style="color:#f87171;font-weight:600">NO DATA</span>'
                ' — nothing on /ugv/imu/data')
            self.r_rate.set("—", BAD)
            self.r_filter.set("—", BAD)
            self.hint.setText(
                "is the micro-ROS agent running?   ./scripts/run/module/uros.sh")
            return

        self.scene.live = True
        self.hint.setText("turn the module in your hand — the model must follow")

        qw = stream.num(imu, "qw")
        qx = stream.num(imu, "qx")
        qy = stream.num(imu, "qy")
        qz = stream.num(imu, "qz")
        if None not in (qw, qx, qy, qz):
            self.scene.set_orientation(qw, qx, qy, qz)
            roll, pitch, yaw = stream.quaternion_to_euler(qw, qx, qy, qz)
            self.horizon.set_attitude(roll, pitch)
            self.r_roll.set(f"{math.degrees(roll):+.1f}°")
            self.r_pitch.set(f"{math.degrees(pitch):+.1f}°")

            # Heading from the FUSED solution when there is one — it is the
            # magnetometer and the GNSS course together. The quaternion's own
            # yaw drifts, and drawing it as a compass invites believing it.
            fused_hdg = stream.num(fus, "heading")
            hdg = fused_hdg if fused_hdg is not None else (math.degrees(yaw) % 360.0)
            self.rose.set_heading(math.radians(hdg))
            self.r_yaw.set(f"{hdg:.1f}°",
                           INK if fused_hdg is not None else MUTED)

        gx = stream.num(imu, "gx", 0.0)
        gy = stream.num(imu, "gy", 0.0)
        gz = stream.num(imu, "gz", 0.0)
        self.gyro.set_values(math.degrees(gx), math.degrees(gy), math.degrees(gz))

        ax = stream.num(imu, "ax")
        ay = stream.num(imu, "ay")
        az = stream.num(imu, "az")
        if None not in (ax, ay, az):
            self.accel.set_values(ax, ay, az)
            # |a| must read one g at rest. Anything else is a scale-factor
            # error, which is invisible in every other reading and silently
            # scales every acceleration a filter will integrate.
            g = math.sqrt(ax * ax + ay * ay + az * az)
            self.r_gravity.set(f"{g:.2f} m/s²", GOOD if 9.4 < g < 10.2 else BAD)

        hz = self.reader.rate["imu"].hz()
        self.r_rate.set(f"{hz:.1f} Hz",
                        GOOD if hz > 20 else (WARN if hz > 1 else BAD))

        filt = sta.get("filter", "—")
        self.r_filter.set(filt or "—", {"running": GOOD, "degraded": WARN,
                                        "waiting-gnss": WARN}.get(filt, MUTED))

        bad = sta.get("imu_bad", "0")
        self.status.setText(
            f'<span style="color:#818fa5">firmware</span> '
            f'<b>{sta.get("fw", "?")}</b> &nbsp; '
            f'<span style="color:#818fa5">bad frames</span> '
            f'<b style="color:{"#4ade80" if bad == "0" else "#facc15"}">{bad}</b>'
            f' &nbsp; <span style="color:#818fa5">worst loop</span> '
            f'<b>{sta.get("loop_max_ms", "—")} ms</b>')

    def closeEvent(self, e):
        self.reader.stop()
        super().closeEvent(e)


def main():
    _fix_qt_plugin_path()
    app = QApplication(sys.argv)
    win = ImuWindow()
    win.show()
    app.aboutToQuit.connect(win.reader.stop)

    # Ctrl-C in the terminal should close the window, not be swallowed by the Qt
    # event loop. Qt does not run Python code while idle, so a SIGINT handler
    # alone never fires — the timer is what gives the interpreter a slice.
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    wake = QTimer()
    wake.start(200)
    wake.timeout.connect(lambda: None)

    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
