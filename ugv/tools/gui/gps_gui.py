#!/usr/bin/env python3
"""The GNSS fix, on an OpenStreetMap.

    ./scripts/run/module/gps.sh
    ./scripts/run/module/gps.sh --offline        never fetch; cache only

Where the vehicle is, where it has been, and how much of that to believe.

Subscribes to /ugv/gnss/fix and /ugv/odom/fused, which the board publishes itself
over micro-ROS — the agent must be running (`./scripts/run/module/uros.sh`).

Tiles are fetched once and cached on disk, so a route driven before goes on
working with no network at all, which is the case that matters on a vehicle.

Mouse: drag to pan, wheel to zoom, double-click to re-centre on the vehicle.
Keys:  F follow  ·  T clear track  ·  +/- zoom  ·  Q quit
"""

import math
import os
import signal
import sys
import json
import threading
import urllib.parse
import urllib.request
from collections import OrderedDict

from PyQt5.QtCore import QPoint, QPointF, QRectF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import (QBrush, QColor, QFont, QImage, QPainter, QPen,
                         QPixmap, QPolygonF)
from PyQt5.QtWidgets import (QApplication, QHBoxLayout, QLabel, QLineEdit,
                             QPushButton, QVBoxLayout, QWidget)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from ugvlib import stream  # noqa: E402

BG = QColor(17, 21, 29)
PANEL = QColor(24, 29, 40, 220)
INK = QColor(226, 232, 240)
MUTED = QColor(129, 143, 165)
GOOD = QColor(74, 222, 128)
WARN = QColor(250, 204, 21)
BAD = QColor(248, 113, 113)
TRACK = QColor(56, 189, 248)
ACCURACY = QColor(56, 189, 248, 48)

TILE_SIZE = 256
CACHE_DIR = os.path.expanduser("~/.cache/ugv/tiles")

# Both public and both requiring attribution, which is drawn on the map.
# OSM's tile policy also asks for a real User-Agent and a low request rate: a
# tile is fetched at most once, ever, because it is then on disk.
LAYERS = {
    "map": {
        "url": "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
        "credit": "© OpenStreetMap contributors",
        "max_zoom": 19,
    },
    "satellite": {
        "url": ("https://server.arcgisonline.com/ArcGIS/rest/services/"
                "World_Imagery/MapServer/tile/{z}/{y}/{x}"),
        "credit": "Imagery © Esri",
        "max_zoom": 19,
    },
}
USER_AGENT = "ugv-gps-gui/1.0 (+https://github.com/adeirman46/UGV)"

# Nominatim, OSM's own geocoder. Its usage policy requires an identifying
# User-Agent and at most one request a second — which a person typing into a
# search box cannot exceed, and the code does not retry.
NOMINATIM_URL = "https://nominatim.openstreetmap.org/search"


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


def deg2num(lat, lon, zoom):
    """WGS84 to Web Mercator tile coordinates, fractional."""
    lat = max(-85.05112878, min(85.05112878, lat))
    lat_rad = math.radians(lat)
    n = 2.0 ** zoom
    x = (lon + 180.0) / 360.0 * n
    y = (1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n
    return x, y


def num2deg(x, y, zoom):
    n = 2.0 ** zoom
    lon = x / n * 360.0 - 180.0
    lat = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * y / n))))
    return lat, lon


class TileCache:
    """Disk-backed, with a small in-memory layer and a fetch thread pool.

    Fetching happens OFF the GUI thread and never blocks a repaint. A tile that
    has not arrived is drawn as empty rather than waited for — a map that
    freezes while the network thinks is worse than a map with a hole in it.
    """

    def __init__(self, offline=False, max_memory=400):
        self.offline = offline
        self.layer = "map"
        self.memory = OrderedDict()
        self.max_memory = max_memory
        self.pending = set()
        self.lock = threading.Lock()
        self.on_tile = None
        os.makedirs(CACHE_DIR, exist_ok=True)

    def credit(self):
        return LAYERS[self.layer]["credit"]

    def path(self, z, x, y):
        # The layer is part of the PATH. Sharing one directory would serve a
        # satellite tile for a map request at the same coordinates, and the
        # picture would simply be wrong with nothing to indicate it.
        return os.path.join(CACHE_DIR, self.layer, str(z), str(x), f"{y}.png")

    def get(self, z, x, y):
        """A QPixmap, or None if it is not here yet."""
        key = (self.layer, z, x, y)
        with self.lock:
            pm = self.memory.get(key)
            if pm is not None:
                self.memory.move_to_end(key)
                return pm

        p = self.path(z, x, y)
        if os.path.exists(p):
            img = QImage(p)
            if not img.isNull():
                pm = QPixmap.fromImage(img)
                with self.lock:
                    self.memory[key] = pm
                    while len(self.memory) > self.max_memory:
                        self.memory.popitem(last=False)
                return pm

        if not self.offline:
            self._fetch_async(z, x, y)
        return None

    def _fetch_async(self, z, x, y):
        key = (self.layer, z, x, y)
        with self.lock:
            # Two things guard the request rate: a tile already being fetched is
            # not fetched again, and a tile on disk is never fetched at all.
            if key in self.pending or len(self.pending) > 8:
                return
            self.pending.add(key)
        threading.Thread(target=self._fetch, args=(z, x, y), daemon=True).start()

    def _fetch(self, z, x, y):
        layer = self.layer
        try:
            url = LAYERS[layer]["url"].format(z=z, x=x, y=y)
            req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
            with urllib.request.urlopen(req, timeout=8) as r:
                data = r.read()
            p = self.path(z, x, y)
            os.makedirs(os.path.dirname(p), exist_ok=True)
            # Write then rename: a fetch interrupted halfway must not leave a
            # truncated PNG that every later run loads and fails on.
            tmp = p + ".part"
            with open(tmp, "wb") as f:
                f.write(data)
            os.replace(tmp, p)
            if self.on_tile:
                self.on_tile()
        except Exception:
            pass          # no network, or a 404 over the sea. The map has a hole.
        finally:
            with self.lock:
                self.pending.discard((layer, z, x, y))


class Geocoder(threading.Thread):
    """One Nominatim lookup, off the GUI thread.

    A thread per search rather than a persistent worker: searches are rare, and
    a lookup that is still running when the next one starts should simply be
    abandoned. `stale` is what abandons it — the window checks it before using
    a result, so an answer to a query the user has already replaced is dropped
    instead of jumping the map somewhere they no longer asked about.
    """

    def __init__(self, query, near, on_result):
        super().__init__(daemon=True)
        self.query = query
        self.near = near               # (lat, lon) to bias towards, or None
        self.on_result = on_result
        self.stale = False

    def run(self):
        try:
            params = {"q": self.query, "format": "jsonv2", "limit": "1"}
            if self.near:
                # A viewbox around the vehicle, so "warung" finds the one down
                # the road rather than one on another continent.
                lat, lon = self.near
                d = 0.25
                params["viewbox"] = f"{lon-d},{lat+d},{lon+d},{lat-d}"
                params["bounded"] = "0"
            url = NOMINATIM_URL + "?" + urllib.parse.urlencode(params)
            req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
            with urllib.request.urlopen(req, timeout=10) as r:
                data = json.loads(r.read().decode("utf-8"))
        except Exception as exc:            # noqa: BLE001 — any failure is "no result"
            if not self.stale:
                self.on_result(None, str(exc))
            return
        if self.stale:
            return
        if not data:
            self.on_result(None, "nothing found")
            return
        hit = data[0]
        self.on_result((float(hit["lat"]), float(hit["lon"]),
                        hit.get("display_name", self.query)), None)


class MapWidget(QWidget):
    repaint_needed = pyqtSignal()

    def __init__(self, cache):
        super().__init__()
        self.cache = cache
        self.zoom = 17
        self.centre_lat = 0.0
        self.centre_lon = 0.0
        self.have_centre = False
        self.follow = True

        self.fix = None            # (lat, lon, accuracy_m, quality, sats)
        self.fused = None          # (lat, lon, sigma_m, heading_deg)
        self.track = []            # [(lat, lon)]
        self.marker = None         # (lat, lon, label) — a search result

        self.drag_from = None
        self.setMouseTracking(True)
        self.setFocusPolicy(Qt.StrongFocus)
        self.setMinimumSize(560, 420)

        self.cache.on_tile = self.repaint_needed.emit
        self.repaint_needed.connect(self.update)

    # ── Data in ────────────────────────────────────────────────────────────

    def set_fix(self, lat, lon, accuracy, quality, sats):
        self.fix = (lat, lon, accuracy, quality, sats)
        if not self.have_centre:
            self.centre_lat, self.centre_lon = lat, lon
            self.have_centre = True
        if self.follow:
            self.centre_lat, self.centre_lon = lat, lon

    def set_fused(self, lat, lon, sigma, heading):
        self.fused = (lat, lon, sigma, heading)
        # The TRACK follows the fused solution, not the raw fix: the fix jumps
        # by metres between epochs and a track drawn from it is a scribble that
        # says nothing about where the vehicle went.
        if not self.track or self._moved_enough(lat, lon):
            self.track.append((lat, lon))
            if len(self.track) > 20000:
                self.track = self.track[-10000:]

    def _moved_enough(self, lat, lon):
        plat, plon = self.track[-1]
        # About half a metre, in degrees. Below that it is noise, and storing it
        # makes a 20 000-point track of a vehicle standing still.
        return abs(lat - plat) > 4.5e-6 or abs(lon - plon) > 4.5e-6

    # ── Projection ─────────────────────────────────────────────────────────

    def latlon_to_px(self, lat, lon):
        cx, cy = deg2num(self.centre_lat, self.centre_lon, self.zoom)
        x, y = deg2num(lat, lon, self.zoom)
        return QPointF((x - cx) * TILE_SIZE + self.width() / 2.0,
                       (y - cy) * TILE_SIZE + self.height() / 2.0)

    def px_to_latlon(self, px, py):
        cx, cy = deg2num(self.centre_lat, self.centre_lon, self.zoom)
        x = cx + (px - self.width() / 2.0) / TILE_SIZE
        y = cy + (py - self.height() / 2.0) / TILE_SIZE
        return num2deg(x, y, self.zoom)

    def metres_per_pixel(self):
        return (156543.03392 * math.cos(math.radians(self.centre_lat))
                / (2.0 ** self.zoom))

    # ── Interaction ────────────────────────────────────────────────────────

    def mousePressEvent(self, e):
        if e.button() == Qt.LeftButton:
            self.drag_from = e.pos()
            self.follow = False        # dragging means you want to look elsewhere
            self.update()

    def mouseMoveEvent(self, e):
        if self.drag_from is not None:
            d = e.pos() - self.drag_from
            cx, cy = deg2num(self.centre_lat, self.centre_lon, self.zoom)
            cx -= d.x() / TILE_SIZE
            cy -= d.y() / TILE_SIZE
            self.centre_lat, self.centre_lon = num2deg(cx, cy, self.zoom)
            self.drag_from = e.pos()
            self.update()

    def mouseReleaseEvent(self, _):
        self.drag_from = None

    def mouseDoubleClickEvent(self, _):
        self.follow = True
        self.update()

    def wheelEvent(self, e):
        # Zoom about the CURSOR, not the centre: zooming toward a corner and
        # having it walk away is the difference between a map you can use and
        # one you fight.
        before = self.px_to_latlon(e.pos().x(), e.pos().y())
        self.zoom = max(2, min(19, self.zoom + (1 if e.angleDelta().y() > 0 else -1)))
        after = self.px_to_latlon(e.pos().x(), e.pos().y())
        self.centre_lat += before[0] - after[0]
        self.centre_lon += before[1] - after[1]
        self.update()

    def keyPressEvent(self, e):
        if e.key() == Qt.Key_F:
            self.follow = True
        elif e.key() == Qt.Key_T:
            self.track.clear()
        elif e.key() in (Qt.Key_Plus, Qt.Key_Equal):
            self.zoom = min(19, self.zoom + 1)
        elif e.key() == Qt.Key_Minus:
            self.zoom = max(2, self.zoom - 1)
        elif e.key() == Qt.Key_M:
            self.cache.layer = "satellite" if self.cache.layer == "map" else "map"
        elif e.key() == Qt.Key_Escape:
            self.marker = None
        elif e.key() == Qt.Key_Q:
            self.window().close()
        self.update()

    # ── Painting ───────────────────────────────────────────────────────────

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), BG)

        if not self.have_centre:
            p.setPen(QPen(MUTED, 1))
            p.setFont(QFont("DejaVu Sans", 12))
            p.drawText(self.rect(), Qt.AlignCenter,
                       "waiting for a fix…\n\nIndoors this can take minutes, "
                       "or never.\nThe antenna needs sky.")
            return

        self._draw_tiles(p)
        self._draw_track(p)
        self._draw_marker(p)
        self._draw_vehicle(p)
        self._draw_scale(p)
        self._draw_credit(p)

    def _draw_tiles(self, p):
        cx, cy = deg2num(self.centre_lat, self.centre_lon, self.zoom)
        n = 2 ** self.zoom
        # Which tiles touch the viewport.
        x0 = int(math.floor(cx - (self.width() / 2.0) / TILE_SIZE))
        x1 = int(math.ceil(cx + (self.width() / 2.0) / TILE_SIZE))
        y0 = int(math.floor(cy - (self.height() / 2.0) / TILE_SIZE))
        y1 = int(math.ceil(cy + (self.height() / 2.0) / TILE_SIZE))

        for tx in range(x0, x1 + 1):
            for ty in range(y0, y1 + 1):
                if ty < 0 or ty >= n:
                    continue
                wrapped = tx % n          # the world repeats east-west
                pm = self.cache.get(self.zoom, wrapped, ty)
                px = (tx - cx) * TILE_SIZE + self.width() / 2.0
                py = (ty - cy) * TILE_SIZE + self.height() / 2.0
                if pm is not None:
                    p.drawPixmap(int(px), int(py), pm)
                else:
                    p.fillRect(QRectF(px, py, TILE_SIZE, TILE_SIZE),
                               QBrush(QColor(30, 36, 48)))
                    p.setPen(QPen(QColor(40, 48, 62), 1))
                    p.drawRect(QRectF(px, py, TILE_SIZE, TILE_SIZE))

    def _draw_track(self, p):
        if len(self.track) < 2:
            return
        pts = [self.latlon_to_px(la, lo) for la, lo in self.track[-4000:]]
        p.setPen(QPen(TRACK, 3, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        p.drawPolyline(QPolygonF(pts))

    def _draw_marker(self, p):
        """A search result: a pin, and its name if there is room."""
        if self.marker is None:
            return
        lat, lon, label = self.marker
        c = self.latlon_to_px(lat, lon)

        # Drawn even when off-screen would put it far outside — clamped to the
        # edge instead, so "it found something, and it is that way" survives a
        # pan rather than the pin simply vanishing.
        edge = 14
        x = max(edge, min(self.width() - edge, c.x()))
        y = max(edge, min(self.height() - edge, c.y()))
        off = (x != c.x() or y != c.y())

        p.setBrush(QBrush(QColor(244, 63, 94)))
        p.setPen(QPen(QColor(0, 0, 0, 150), 1))
        p.drawPolygon(QPolygonF([QPointF(x, y), QPointF(x - 7, y - 16),
                                 QPointF(x + 7, y - 16)]))
        p.drawEllipse(QPointF(x, y - 18), 8, 8)

        if not off:
            p.setFont(QFont("DejaVu Sans", 9))
            text = label if len(label) < 46 else label[:43] + "…"
            box = QRectF(x + 12, y - 30, min(320, self.width() - x - 20), 20)
            p.setBrush(QBrush(QColor(17, 21, 29, 205)))
            p.setPen(Qt.NoPen)
            p.drawRoundedRect(box, 3, 3)
            p.setPen(QPen(INK, 1))
            p.drawText(box.adjusted(6, 0, -4, 0), Qt.AlignVCenter | Qt.AlignLeft, text)

    def _draw_vehicle(self, p):
        if self.fused is not None:
            lat, lon, sigma, heading = self.fused
        elif self.fix is not None:
            lat, lon, sigma, heading = self.fix[0], self.fix[1], self.fix[2], None
        else:
            return

        c = self.latlon_to_px(lat, lon)
        mpp = self.metres_per_pixel()

        # The accuracy circle is the filter's own sigma, drawn to scale. It is
        # the difference between a dot you can act on and a dot you cannot, and
        # a map that shows only the dot invites believing all of them equally.
        if sigma and mpp > 0:
            rpx = sigma / mpp
            if rpx > 2:
                p.setBrush(QBrush(ACCURACY))
                p.setPen(QPen(TRACK, 1))
                p.drawEllipse(c, rpx, rpx)

        if heading is not None:
            p.save()
            p.translate(c)
            p.rotate(heading)
            p.setBrush(QBrush(WARN))
            p.setPen(QPen(QColor(0, 0, 0, 160), 1))
            p.drawPolygon(QPolygonF([QPointF(0, -14), QPointF(9, 10),
                                     QPointF(0, 5), QPointF(-9, 10)]))
            p.restore()
        else:
            p.setBrush(QBrush(WARN))
            p.setPen(QPen(QColor(0, 0, 0, 160), 1))
            p.drawEllipse(c, 6, 6)

    def _draw_scale(self, p):
        mpp = self.metres_per_pixel()
        # A round number of metres that lands near 120 px.
        target = 120 * mpp
        nice = 1
        for candidate in (1, 2, 5, 10, 20, 50, 100, 200, 500,
                          1000, 2000, 5000, 10000):
            if candidate <= target:
                nice = candidate
        px = nice / mpp
        x0, y0 = 16, self.height() - 30

        # A dark plate under it. OSM tiles are LIGHT, and light-on-light is a
        # scale bar that is drawn, correct, and invisible — which is what the
        # first render showed.
        p.setBrush(QBrush(QColor(17, 21, 29, 190)))
        p.setPen(Qt.NoPen)
        p.drawRoundedRect(QRectF(x0 - 8, y0 - 26, px + 16, 34), 4, 4)

        p.setPen(QPen(INK, 2))
        p.drawLine(int(x0), int(y0), int(x0 + px), int(y0))
        p.drawLine(int(x0), int(y0 - 5), int(x0), int(y0 + 5))
        p.drawLine(int(x0 + px), int(y0 - 5), int(x0 + px), int(y0 + 5))
        p.setFont(QFont("DejaVu Sans", 9))
        label = f"{nice} m" if nice < 1000 else f"{nice // 1000} km"
        p.drawText(QRectF(x0, y0 - 24, px, 18), Qt.AlignCenter, label)

    def _draw_credit(self, p):
        # OpenStreetMap's licence requires attribution. It is not decoration.
        text = self.cache.credit()
        p.setFont(QFont("DejaVu Sans", 8))
        box = QRectF(self.width() - 190, self.height() - 17, 184, 15)
        p.setBrush(QBrush(QColor(17, 21, 29, 190)))
        p.setPen(Qt.NoPen)
        p.drawRoundedRect(box, 3, 3)
        p.setPen(QPen(INK, 1))
        p.drawText(box.adjusted(0, 0, -5, 0), Qt.AlignRight | Qt.AlignVCenter, text)


def _button(text, tip=""):
    b = QPushButton(text)
    b.setCursor(Qt.PointingHandCursor)
    if tip:
        b.setToolTip(tip)
    b.setStyleSheet(
        "QPushButton{background:#1b2130;color:#e2e8f0;border:1px solid #2f3a4e;"
        "border-radius:4px;padding:6px 12px;font-size:10pt;}"
        "QPushButton:hover{background:#243044;}"
        "QPushButton:pressed{background:#0f141d;}")
    return b


class GpsWindow(QWidget):
    def __init__(self, offline=False):
        super().__init__()
        self.setWindowTitle("UGV — GNSS")
        self.resize(1040, 760)
        self.setStyleSheet(f"background:{BG.name()};")

        self.reader = stream.BoardReader("ugv_gps_gui")
        self.reader.start()

        self.map = MapWidget(TileCache(offline=offline))
        self.geocoder = None

        # ── Search ─────────────────────────────────────────────────────────
        self.search = QLineEdit()
        self.search.setPlaceholderText("search a place, or paste  lat, lon  —  Enter")
        self.search.setStyleSheet(
            "QLineEdit{background:#1b2130;color:#e2e8f0;border:1px solid #2f3a4e;"
            "border-radius:4px;padding:7px 10px;font-size:11pt;}"
            "QLineEdit:focus{border-color:#38bdf8;}")
        self.search.returnPressed.connect(self.do_search)

        self.btn_go = _button("Search")
        self.btn_go.clicked.connect(self.do_search)
        self.btn_layer = _button("Satellite", "OpenStreetMap or Esri imagery  (M)")
        self.btn_layer.clicked.connect(self.toggle_layer)
        self.btn_recentre = _button("Recentre", "follow the vehicle again  (F)")
        self.btn_recentre.clicked.connect(self.recentre)
        self.btn_clear = _button("Clear", "drop the search pin and the track  (Esc / T)")
        self.btn_clear.clicked.connect(self.clear_overlays)

        bar = QHBoxLayout()
        bar.setContentsMargins(8, 8, 8, 4)
        bar.addWidget(self.search, 1)
        for b in (self.btn_go, self.btn_layer, self.btn_recentre, self.btn_clear):
            bar.addWidget(b)

        self.status = QLabel()
        self.status.setStyleSheet(
            f"background:{PANEL.name()};color:{INK.name()};"
            "padding:8px;font-size:11pt;")
        self.status.setTextFormat(Qt.RichText)

        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)
        lay.addLayout(bar)
        lay.addWidget(self.map, 1)
        lay.addWidget(self.status)

        t = QTimer(self)
        t.timeout.connect(self.refresh)
        t.start(200)          # 5 Hz: the fix arrives at 1 Hz, the fused at 25

    # ── Controls ───────────────────────────────────────────────────────────

    def toggle_layer(self):
        c = self.map.cache
        c.layer = "satellite" if c.layer == "map" else "map"
        self.btn_layer.setText("Map" if c.layer == "satellite" else "Satellite")
        self.map.update()

    def recentre(self):
        self.map.follow = True
        self.map.update()

    def clear_overlays(self):
        self.map.marker = None
        self.map.track.clear()
        self.map.update()

    def do_search(self):
        text = self.search.text().strip()
        if not text:
            return

        # "lat, lon" is handled WITHOUT a network round trip. Pasting coordinates
        # is the commonest thing anyone does here, and sending them to a geocoder
        # to be told where they already are is slow and can fail offline.
        coords = _parse_latlon(text)
        if coords:
            self.goto(coords[0], coords[1], f"{coords[0]:.5f}, {coords[1]:.5f}")
            return

        if self.map.cache.offline:
            self.search.setPlaceholderText("search needs the network (--offline is set)")
            return

        if self.geocoder is not None:
            self.geocoder.stale = True     # abandon the previous lookup
        near = (self.map.centre_lat, self.map.centre_lon) if self.map.have_centre else None
        self.geocoder = Geocoder(text, near, self._on_geocode)
        self.geocoder.start()
        self.search.setEnabled(False)

    def _on_geocode(self, hit, error):
        # Called on the GEOCODER's thread. Qt widgets may only be touched from
        # the GUI thread, so nothing is drawn here — the result is parked and the
        # 5 Hz timer picks it up.
        self._pending_result = (hit, error)

    def goto(self, lat, lon, label):
        self.map.marker = (lat, lon, label)
        self.map.centre_lat, self.map.centre_lon = lat, lon
        self.map.follow = False        # looking somewhere else, deliberately
        self.map.zoom = max(self.map.zoom, 16)
        self.map.update()

    # ── Refresh ────────────────────────────────────────────────────────────

    def refresh(self):
        pending = getattr(self, "_pending_result", None)
        if pending is not None:
            self._pending_result = None
            self.search.setEnabled(True)
            hit, error = pending
            if hit:
                self.goto(hit[0], hit[1], hit[2])
                self.search.setText("")
                self.search.setPlaceholderText(hit[2][:60])
            else:
                self.search.setPlaceholderText(f"no result — {error}")

        _imu, gns, fus, sta = self.reader.snapshot()

        if self.reader.silent_for() > 2.0:
            self.status.setText(
                '<span style="color:#f87171;font-weight:600">NO DATA</span> — '
                'no messages on /ugv/gnss/fix. Is the micro-ROS agent running? '
                './scripts/run/module/uros.sh')
            self.map.update()
            return

        q = int(stream.num(gns, "quality", 0) or 0)
        sats = int(stream.num(gns, "sats", 0) or 0)
        lat = stream.num(gns, "lat")
        lon = stream.num(gns, "lon")
        acc = stream.num(gns, "accuracy")

        if lat is not None and lon is not None and q > 0:
            self.map.set_fix(lat, lon, acc or 0.0, q, sats)

        # THE EKF'S ANSWER FIRST, when something is publishing one.
        #
        # /gps/filtered is robot_localization's estimate converted back to
        # latitude and longitude — the thing ekf_gps_imu.sh exists to produce.
        # The board's own /ugv/odom/fused is the fallback: it is the firmware's
        # much simpler filter, and on a vehicle running the EKF it is the older,
        # worse answer to the same question.
        ekf = getattr(self.reader, "fused", {}) or {}
        flat = stream.num(ekf, "lat")
        flon = stream.num(ekf, "lon")
        if flat is not None and flon is not None:
            sigma = stream.num(ekf, "accuracy")
            hdg = stream.num(fus, "heading")     # heading still comes from the board
            self.map.set_fused(flat, flon, sigma or 0.0, hdg)
        else:
            flat = stream.num(fus, "lat")
            flon = stream.num(fus, "lon")
            sigma = stream.num(fus, "sigma")
            hdg = stream.num(fus, "heading")
            if flat is not None and flon is not None:
                self.map.set_fused(flat, flon, sigma or 0.0, hdg)

        self.map.update()

        qname, _ = stream.QUALITY.get(q, ("?", "bad"))
        qcol = "#4ade80" if q in (2, 4, 5) else ("#facc15" if q == 1 else "#f87171")
        scol = "#4ade80" if sats >= 8 else ("#facc15" if sats >= 4 else "#f87171")
        follow = "following" if self.map.follow else "free"
        pos = f"{flat:.7f}, {flon:.7f}" if flat is not None else "—"
        sig = f"{sigma:.2f} m" if sigma is not None else "—"
        spd = stream.num(fus, "speed")
        speed = f"{spd:.2f} m/s" if spd is not None else "—"

        def chip(label, value, colour="#e2e8f0"):
            return (f'<span style="color:#818fa5">{label}</span> '
                    f'<span style="color:{colour};font-weight:600">{value}</span>')

        self.status.setText(" &nbsp; ".join([
            chip("fix", qname, qcol),
            chip("sats", str(sats), scol),
            chip("&sigma;", sig),
            chip("speed", speed),
            f'<span style="color:#818fa5">{pos}</span>',
            f'<span style="color:#818fa5">z{self.map.zoom} · '
            f'{self.map.cache.layer} · {follow}</span>',
        ]))

    def closeEvent(self, e):
        self.reader.stop()
        super().closeEvent(e)


def _parse_latlon(text):
    """"-6.935, 107.650" -> (lat, lon), or None."""
    parts = [p.strip() for p in text.replace(";", ",").split(",")]
    if len(parts) != 2:
        return None
    try:
        lat, lon = float(parts[0]), float(parts[1])
    except ValueError:
        return None
    # Reject impossible pairs rather than centring the map on nowhere.
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
        return None
    return (lat, lon)


def main():
    offline = "--offline" in sys.argv
    _fix_qt_plugin_path()
    app = QApplication(sys.argv)
    win = GpsWindow(offline=offline)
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
