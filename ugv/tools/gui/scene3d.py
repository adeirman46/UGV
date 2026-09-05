"""A small painter's-algorithm 3-D renderer, and an aircraft to put in it.

Ported from VisionPilot's `imu_yahboom_10axis/viewer/scene3d.cpp` so the two
projects show the same model in the same way — the same axes, the same camera,
the same shading.

No OpenGL. A few hundred quads sorted back-to-front and filled with QPainter is
more than fast enough for one model at 30 fps, and it works over X forwarding and
inside a container with no GPU — which is where this actually gets used.

Axes are the sensor's own, as its datasheet draws them on the board:

    x forward (nose)   y left   z up
"""

import math

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QPen, QPolygonF

BODY = QColor(236, 239, 244)
WING = QColor(214, 222, 235)
TRIM = QColor(96, 165, 250)
GRID = QColor(58, 70, 92)
MUTED = QColor(129, 143, 165)
AXIS_X = QColor(239, 68, 68)
AXIS_Y = QColor(34, 197, 94)
AXIS_Z = QColor(59, 130, 246)


# ── Vector helpers ──────────────────────────────────────────────────────────

def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def norm(v):
    n = math.sqrt(dot(v, v))
    return (v[0] / n, v[1] / n, v[2] / n) if n > 1e-12 else (0.0, 0.0, 0.0)


def rotate(q, v):
    """Rotate v by the quaternion q = (w, x, y, z)."""
    w, x, y, z = q
    # v + 2*q_vec × (q_vec × v + w*v) — the standard form, no matrix needed.
    t = (2.0 * (y * v[2] - z * v[1]),
         2.0 * (z * v[0] - x * v[2]),
         2.0 * (x * v[1] - y * v[0]))
    return (v[0] + w * t[0] + (y * t[2] - z * t[1]),
            v[1] + w * t[1] + (z * t[0] - x * t[2]),
            v[2] + w * t[2] + (x * t[1] - y * t[0]))


# ── The model ───────────────────────────────────────────────────────────────

class Mesh:
    def __init__(self):
        self.v = []      # vertices
        self.f = []      # (indices, colour)


def _add_box(m, c, half, col):
    b = len(m.v)
    for i in range(8):
        m.v.append((c[0] + (half[0] if i & 1 else -half[0]),
                    c[1] + (half[1] if i & 2 else -half[1]),
                    c[2] + (half[2] if i & 4 else -half[2])))
    for q in ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1),
              (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)):
        m.f.append(([b + i for i in q], col))


def _add_cone_x(m, base_x, tip_x, r, col, segments=10):
    """A ring pulled forward to a point, so the model has an unmistakable front
    end even when it is pointing straight at the camera."""
    b = len(m.v)
    for i in range(segments):
        a = 2.0 * math.pi * i / segments
        m.v.append((base_x, r * math.cos(a), r * math.sin(a)))
    tip = len(m.v)
    m.v.append((tip_x, 0.0, 0.0))
    for i in range(segments):
        j = (i + 1) % segments
        m.f.append(([b + i, b + j, tip], col))


def make_aircraft():
    m = Mesh()
    _add_box(m, (0.05, 0.0, 0.0), (1.35, 0.16, 0.17), BODY)     # fuselage
    _add_cone_x(m, 1.40, 1.95, 0.16, TRIM)                      # nose
    _add_box(m, (0.10, 0.0, 0.10), (0.42, 1.75, 0.045), WING)   # main wing
    _add_box(m, (-1.15, 0.0, 0.06), (0.26, 0.62, 0.04), WING)   # stabiliser
    _add_box(m, (-1.15, 0.0, 0.42), (0.24, 0.035, 0.32), TRIM)  # fin
    _add_box(m, (0.62, 0.0, 0.16), (0.34, 0.12, 0.09), TRIM)    # canopy
    return m


# ── Camera ──────────────────────────────────────────────────────────────────

class Renderer:
    def __init__(self):
        self.reset_camera()
        self.viewport = QRectF(0, 0, 400, 400)
        self.focal = 320.0

    def reset_camera(self):
        self.azimuth = 38.0
        self.elevation = 22.0
        self.distance = 8.5

    def set_viewport(self, r):
        self.viewport = r
        # Keep the model the same apparent size whatever the window does.
        self.focal = max(240.0, min(r.width(), r.height() * 1.35) * 0.95)

    def orbit(self, d_az, d_el):
        self.azimuth = (self.azimuth + d_az) % 360.0
        self.elevation = max(-85.0, min(85.0, self.elevation + d_el))

    def zoom(self, factor):
        self.distance = max(3.0, min(30.0, self.distance * factor))

    def to_camera(self, p):
        """World to camera space. z is depth, growing away from the eye."""
        az = math.radians(self.azimuth)
        el = math.radians(self.elevation)
        ca, sa = math.cos(az), math.sin(az)
        ce, se = math.cos(el), math.sin(el)

        # Orbit: rotate the world by -azimuth about z, then -elevation about y.
        x1 = p[0] * ca + p[1] * sa
        y1 = -p[0] * sa + p[1] * ca
        z1 = p[2]

        x2 = x1 * ce + z1 * se
        z2 = -x1 * se + z1 * ce
        # Camera looks along +x after the orbit; remap so z is depth.
        return (y1, z2, self.distance - x2)

    def project(self, p):
        """(QPointF, ok). Points at or behind the eye do not project."""
        c = self.to_camera(p)
        if c[2] < 0.1:
            return QPointF(), False
        k = self.focal / c[2]
        return QPointF(self.viewport.center().x() + c[0] * k,
                       self.viewport.center().y() - c[1] * k), True

    # ── Drawing ────────────────────────────────────────────────────────────

    def draw_grid(self, p, line, accent, extent=4, step=0.5):
        """A ground plane at z = -1, for a sense of level and scale."""
        n = int(extent / step)
        for i in range(-n, n + 1):
            a = i * step
            for seg in (((a, -extent, -1.0), (a, extent, -1.0)),
                        ((-extent, a, -1.0), (extent, a, -1.0))):
                p0, ok0 = self.project(seg[0])
                p1, ok1 = self.project(seg[1])
                if ok0 and ok1:
                    p.setPen(QPen(accent if i == 0 else line, 1.6 if i == 0 else 0.8))
                    p.drawLine(p0, p1)

    def draw_shadow(self, p, mesh, q, at=(0.0, 0.0, 0.0)):
        """Flattened onto the grid. Cheap, and it is what makes the model look
        like it is somewhere rather than floating in a void."""
        pts = []
        for idx, _ in mesh.f:
            poly = QPolygonF()
            ok = True
            for i in idx:
                r = rotate(q, mesh.v[i])
                pt, good = self.project((r[0] + at[0], r[1] + at[1], -0.999))
                if not good:
                    ok = False
                    break
                poly << pt
            if ok and poly.size() >= 3:
                pts.append(poly)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(0, 0, 0, 46))
        for poly in pts:
            p.drawPolygon(poly)

    def draw_mesh(self, p, mesh, q, at=(0.0, 0.0, 0.0)):
        light = norm((0.4, 0.55, 0.75))
        polys = []

        for idx, col in mesh.f:
            poly = QPolygonF()
            world = []
            depth = 0.0
            ok = True
            for i in idx:
                r = rotate(q, mesh.v[i])
                w = (r[0] + at[0], r[1] + at[1], r[2] + at[2])
                world.append(w)
                pt, good = self.project(w)
                if not good:
                    ok = False
                    break
                poly << pt
                depth += self.to_camera(w)[2]
            if not ok or poly.size() < 3:
                continue
            depth /= len(idx)

            n = norm(cross(sub(world[1], world[0]), sub(world[2], world[0])))
            # Two-sided lighting: the model is a thin shell, so a face turned
            # away is still visible from inside and should not go black.
            s = 0.42 + 0.58 * abs(dot(n, light))
            c = QColor(min(255, int(col.red() * s)),
                       min(255, int(col.green() * s)),
                       min(255, int(col.blue() * s)))
            polys.append((depth, poly, c))

        # Painter's algorithm: far faces first.
        polys.sort(key=lambda t: -t[0])
        p.setPen(QPen(QColor(0, 0, 0, 60), 0.6))
        for _, poly, c in polys:
            p.setBrush(c)
            p.drawPolygon(poly)

    def draw_axes(self, p, q, at=(0.0, 0.0, 0.0), labels=True):
        """The BODY axes, rotating with the model — so which way the sensor
        thinks is forward is visible, not inferred."""
        origin, ok = self.project(at)
        if not ok:
            return
        for vec, col, name in (((2.4, 0, 0), AXIS_X, "x"),
                               ((0, 2.4, 0), AXIS_Y, "y"),
                               ((0, 0, 2.4), AXIS_Z, "z")):
            r = rotate(q, vec)
            end, good = self.project((r[0] + at[0], r[1] + at[1], r[2] + at[2]))
            if not good:
                continue
            p.setPen(QPen(col, 2.0))
            p.drawLine(origin, end)
            if labels:
                p.drawText(QRectF(end.x() - 8, end.y() - 10, 16, 16),
                           Qt.AlignCenter, name)
