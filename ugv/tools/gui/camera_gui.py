#!/usr/bin/env python3
"""A camera, with detections drawn on it.

    ./scripts/run/module/camera_segmentation.sh
    ./scripts/run/module/camera_segmentation.sh --devices 2
    ./scripts/run/module/camera_segmentation.sh --seg-camera 2

Captures with `cv2.VideoCapture` and, when a model is given, runs it with
onnxruntime and draws the boxes. With no model it still shows the picture and
says so — a viewer that refuses to start because inference is unavailable is a
viewer you cannot use to check the camera.

The decode is the same shape everywhere it appears, and the copies
traps are the same:

  * the LETTERBOX INVERSE. Off by the padding and every box sits a few pixels
    from its object. The demo looks fine and the costmap gets obstacles in the
    wrong place.
  * the OUTPUT LAYOUT. v8 has no objectness and v5 does; reading one as the
    other produces plausible boxes from garbage rather than an error.
"""

import argparse
import math
import os
import sys
import time

import cv2
import numpy as np
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen, QPixmap
from PyQt5.QtWidgets import (QApplication, QCheckBox, QComboBox, QGridLayout,
                             QHBoxLayout, QLabel,
                             QPushButton, QVBoxLayout, QWidget)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

BG = QColor(17, 21, 29)
PANEL = QColor(24, 29, 40)
INK = QColor(226, 232, 240)
MUTED = QColor(129, 143, 165)
GOOD = QColor(74, 222, 128)
WARN = QColor(250, 204, 21)
BAD = QColor(248, 113, 113)

# 80 COCO names, so a class id becomes a word. A number is not a detection you
# can act on.
COCO = (
    "person bicycle car motorcycle airplane bus train truck boat traffic-light "
    "fire-hydrant stop-sign parking-meter bench bird cat dog horse sheep cow "
    "elephant bear zebra giraffe backpack umbrella handbag tie suitcase frisbee "
    "skis snowboard sports-ball kite baseball-bat baseball-glove skateboard "
    "surfboard tennis-racket bottle wine-glass cup fork knife spoon bowl banana "
    "apple sandwich orange broccoli carrot hot-dog pizza donut cake chair couch "
    "potted-plant bed dining-table toilet tv laptop mouse remote keyboard "
    "cell-phone microwave oven toaster sink refrigerator book clock vase "
    "scissors teddy-bear hair-drier toothbrush"
).split()

# A stable colour per class, so the same thing is the same colour every frame.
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


def class_colour(cid):
    h = (cid * 47) % 360
    c = QColor()
    c.setHsv(h, 190, 245)
    return c


# ── Inference ───────────────────────────────────────────────────────────────

def letterbox(img, size):
    """Resize keeping aspect, pad to square. Returns (padded, scale, dx, dy).

    The scale and offsets are RETURNED, not recomputed later. Recomputing is how
    the inverse ends up disagreeing with the forward transform.
    """
    h, w = img.shape[:2]
    s = min(size / w, size / h)
    nw, nh = int(round(w * s)), int(round(h * s))
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    out = np.full((size, size, 3), 114, dtype=np.uint8)
    dx, dy = (size - nw) // 2, (size - nh) // 2
    out[dy:dy + nh, dx:dx + nw] = resized
    return out, s, dx, dy


def nms(boxes, scores, iou_threshold):
    """Per-class NMS is the caller's job; this does one class.

    Global NMS across classes deletes the person standing in front of the car —
    intermittently, depending which scored higher, which presents as a flaky
    detector rather than as a bug.
    """
    idx = np.argsort(scores)[::-1]
    keep = []
    while idx.size:
        i = idx[0]
        keep.append(i)
        if idx.size == 1:
            break
        xx1 = np.maximum(boxes[i, 0], boxes[idx[1:], 0])
        yy1 = np.maximum(boxes[i, 1], boxes[idx[1:], 1])
        xx2 = np.minimum(boxes[i, 2], boxes[idx[1:], 2])
        yy2 = np.minimum(boxes[i, 3], boxes[idx[1:], 3])
        inter = np.maximum(0, xx2 - xx1) * np.maximum(0, yy2 - yy1)
        area_i = (boxes[i, 2] - boxes[i, 0]) * (boxes[i, 3] - boxes[i, 1])
        area_o = ((boxes[idx[1:], 2] - boxes[idx[1:], 0]) *
                  (boxes[idx[1:], 3] - boxes[idx[1:], 1]))
        iou = inter / np.maximum(area_i + area_o - inter, 1e-9)
        idx = idx[1:][iou <= iou_threshold]
    return keep


class VideoWidget(QWidget):
    def __init__(self):
        super().__init__()
        self.frame = None
        self.detections = []
        self.setMinimumSize(640, 480)

    placeholder = "no frames\n\n./scripts/run/module/camera_segmentation.sh --list"

    def set_frame(self, frame, detections, placeholder=None):
        if placeholder is not None:
            self.placeholder = placeholder
        self.frame = frame
        self.detections = detections
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), BG)

        if self.frame is None:
            p.setPen(QPen(MUTED, 1))
            p.setFont(QFont("DejaVu Sans", 12))
            p.drawText(self.rect(), Qt.AlignCenter, self.placeholder)
            return

        h, w = self.frame.shape[:2]
        rgb = cv2.cvtColor(self.frame, cv2.COLOR_BGR2RGB)
        img = QImage(rgb.data, w, h, 3 * w, QImage.Format_RGB888)
        pm = QPixmap.fromImage(img).scaled(self.width(), self.height(),
                                           Qt.KeepAspectRatio, Qt.SmoothTransformation)
        ox = (self.width() - pm.width()) // 2
        oy = (self.height() - pm.height()) // 2
        p.drawPixmap(ox, oy, pm)

        # The boxes are in FRAME pixels; the pixmap is scaled and centred, so
        # they are mapped the same way rather than drawn on the original scale.
        sx, sy = pm.width() / w, pm.height() / h
        p.setFont(QFont("DejaVu Sans", 9, QFont.Bold))
        for cid, conf, x1, y1, x2, y2 in self.detections:
            col = class_colour(cid)
            rx, ry = ox + x1 * sx, oy + y1 * sy
            rw, rh = (x2 - x1) * sx, (y2 - y1) * sy
            p.setPen(QPen(col, 2))
            p.setBrush(Qt.NoBrush)
            p.drawRect(int(rx), int(ry), int(rw), int(rh))

            name = COCO[cid] if cid < len(COCO) else f"class {cid}"
            label = f"{name} {conf:.2f}"
            fm = p.fontMetrics()
            tw = fm.horizontalAdvance(label) + 10
            p.setBrush(col)
            p.setPen(Qt.NoPen)
            p.drawRect(int(rx), int(ry) - 18, tw, 18)
            p.setPen(QPen(QColor(17, 21, 29), 1))
            p.drawText(int(rx) + 5, int(ry) - 5, label)


# ── Where the frames come from ──────────────────────────────────────────────
# Two sources, one interface (`read() -> frame or None`).
#
# A V4L2 device can be STREAMED BY ONE PROCESS AT A TIME. So when the capture
# node already owns the camera — which is the normal case, it is what publishes
# the topics the rest of the vehicle consumes — this window must subscribe
# rather than open the device, or the two silently starve each other.
#
# Opening the device directly stays available for looking at a camera on its
# own, with no ROS graph at all.
class TopicSource:
    """Frames from a ROS 2 image topic."""

    def __init__(self, topic):
        import rclpy
        # Explicitly: `import rclpy` alone does NOT bring in the submodule, and
        # rclpy.executors then raises AttributeError when the window opens.
        import rclpy.executors
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image

        self.topic = topic
        self._frame = None
        if not rclpy.ok():
            rclpy.init(args=None)
        self._rclpy = rclpy
        # A UNIQUE name per source. Several cells subscribe at once, and ROS
        # warns — then shares one rosout publisher between them, so destroying
        # any one silences the rest.
        import itertools
        global _NODE_SEQ
        _NODE_SEQ = globals().get("_NODE_SEQ", itertools.count())
        self._node = Node(f"ugv_camera_gui_{next(_NODE_SEQ)}")
        # SENSOR QoS: the publisher is best-effort, and a reliable subscription
        # to a best-effort publisher matches nothing at all — no error, no
        # frames, which looks exactly like a dead camera.
        self._node.create_subscription(
            Image, topic, self._on_image, qos_profile_sensor_data)

        import threading
        self._exec = rclpy.executors.SingleThreadedExecutor()
        self._exec.add_node(self._node)
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._stop = False
        self._thread.start()

    def _spin(self):
        # Teardown races: the context can go down between the ok() check and the
        # spin. That is a normal exit, not a fault, and a traceback printed as
        # the window closes reads like a crash to whoever is watching.
        try:
            while not self._stop and self._rclpy.ok():
                try:
                    self._exec.spin_once(timeout_sec=0.1)
                except Exception:
                    if self._stop or not self._rclpy.ok():
                        return
                    raise
        finally:
            # Same thread that created it. See release().
            try:
                self._exec.remove_node(self._node)
            except Exception:                    # noqa: BLE001
                pass
            try:
                self._node.destroy_node()
            except Exception:                    # noqa: BLE001
                pass

    def _on_image(self, msg):
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        try:
            if msg.encoding in ("bgr8", "rgb8"):
                img = buf.reshape(msg.height, msg.width, 3)
                if msg.encoding == "rgb8":
                    img = img[:, :, ::-1]
            elif msg.encoding == "mono8":
                img = cv2.cvtColor(buf.reshape(msg.height, msg.width),
                                   cv2.COLOR_GRAY2BGR)
            else:
                return
        except ValueError:
            return          # a truncated message; the next one will be whole
        self._frame = np.ascontiguousarray(img)

    def read(self):
        return self._frame

    def label(self):
        return self.topic

    def release(self):
        """Stop the spin thread, then let IT destroy the node.

        An rclpy node must be destroyed on the thread that spins it. Tearing it
        down from the GUI thread while spin_once() is still inside aborts the
        whole process:

            terminate called without an active exception

        — after the window has already gone, so it reads as an unrelated crash.
        Signal, join, and the thread does the rest in its own finally.
        """
        self._stop = True
        t = getattr(self, "_thread", None)
        if t is not None and t.is_alive():
            t.join(timeout=2.0)


def _ade20k_palette():
    """150 distinct colours, generated, not typed out.

    The exact hues do not matter — what matters is that neighbouring class ids
    look nothing alike, so a boundary between two classes is visible. A golden
    ratio walk around the hue circle gives that for any number of classes.
    """
    import colorsys
    out = np.zeros((256, 3), dtype=np.uint8)
    for i in range(256):
        h = (i * 0.61803398875) % 1.0
        v = 0.75 + 0.25 * ((i // 3) % 2)
        r, g, b = colorsys.hsv_to_rgb(h, 0.72, v)
        out[i] = (int(b * 255), int(g * 255), int(r * 255))   # BGR
    return out


class MaskSource(TopicSource):
    """A segmentation topic, coloured.

    Two shapes arrive on two different topics and they mean different things:

      /ugv/segmentation/mask     mono8, TWO values — 0 drivable, 255 not. What
                                 the costmap consumes. Painted green/red.
      /ugv/segmentation/classes  mono8, the model's OWN 150 ADE20K ids. What
                                 SegFormer actually predicted. Painted with a
                                 palette.

    Which one you are looking at is decided by the topic name, because the two
    are indistinguishable from the message alone — and mistaking the class map
    for the binary mask paints class 1 "drivable" and everything else "blocked",
    which looks plausible and is nonsense.
    """

    DRIVABLE = (60, 200, 90)      # BGR
    BLOCKED = (60, 70, 235)
    PALETTE = _ade20k_palette()

    def __init__(self, topic):
        self.binary = topic.rstrip("/").endswith("/mask")
        self.last_ids = None
        super().__init__(topic)

    def _on_image(self, msg):
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        try:
            if msg.encoding == "mono8":
                m = buf.reshape(msg.height, msg.width)
                if self.binary:
                    out = np.empty((msg.height, msg.width, 3), dtype=np.uint8)
                    # A midpoint, not == 255: a mask resampled anywhere on its
                    # way here carries intermediate values, and testing for
                    # equality would silently colour them drivable.
                    blocked = m > 127
                    out[blocked] = self.BLOCKED
                    out[~blocked] = self.DRIVABLE
                else:
                    out = self.PALETTE[m]
                    self.last_ids = m
                self._frame = np.ascontiguousarray(out)
                return
            if msg.encoding in ("bgr8", "rgb8"):
                img = buf.reshape(msg.height, msg.width, 3)
                self._frame = np.ascontiguousarray(
                    img if msg.encoding == "bgr8" else img[:, :, ::-1])
        except ValueError:
            return


class DeviceSource:
    """Frames straight from a V4L2 device."""

    def __init__(self, device, width, height, fps):
        arg = int(device) if str(device).isdigit() else device
        # CAP_V4L2 explicitly: left to choose, OpenCV may pick GStreamer, which
        # on a partial install fails in a way that reads like a missing camera.
        self.cap = cv2.VideoCapture(arg, cv2.CAP_V4L2)
        self.device = device
        if not self.cap.isOpened():
            self.cap = None
            return
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        # ONE frame of buffer. V4L2's default queue hands you the oldest frame
        # it has, so a viewer that reads slower than the camera falls further
        # and further behind — it looks like lag and it is lag, several frames
        # of it, on a link with none.
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    def read(self):
        if self.cap is None:
            return None
        ok, frame = self.cap.read()
        return frame if ok else None

    def label(self):
        return str(self.device)

    def release(self):
        if self.cap is not None:
            self.cap.release()
        self.cap = None


def _load_labels():
    """ADE20K class names, written next to the model by the export.

    A colour with no name is decoration. The point of showing the model's own
    150 classes rather than the two-value collapse is to see WHAT it thinks
    something is, and that needs the word.
    """
    here = os.environ.get("UGV_PROJECT", "")
    candidates = [
        os.path.join(here, "models", "segformer_b0.labels.txt") if here else "",
        "/workspace/ugv/models/segformer_b0.labels.txt",
        os.path.join(os.path.dirname(os.path.abspath(__file__)),
                     "..", "..", "models", "segformer_b0.labels.txt"),
    ]
    for path in candidates:
        if not path or not os.path.isfile(path):
            continue
        names = {}
        for line in open(path):
            parts = line.rstrip("\n").split("\t")
            if len(parts) >= 2 and parts[0].strip().isdigit():
                names[int(parts[0])] = parts[1].strip()
        if names:
            return names
    return {}


LABELS = _load_labels()


class BlendedSource:
    """A camera with the segmentation mask painted over it.

    One cell, two subscriptions. The mask alone is a flat red/green rectangle
    with no context; the camera alone tells you nothing about what the model
    thinks. Only the two together answer the question you actually have, which
    is whether it is calling the ground ground.
    """

    def __init__(self, image_topic, mask_topic, alpha=0.45):
        self.image = TopicSource(image_topic)
        self.mask = MaskSource(mask_topic)
        self.alpha = float(alpha)
        self._label = f"segmentation ({image_topic})"

    def top_classes(self, k=6):
        """The classes actually on screen, largest area first."""
        ids = self.mask.last_ids
        if ids is None:
            return []
        vals, counts = np.unique(ids, return_counts=True)
        order = np.argsort(-counts)[:k]
        total = float(ids.size)
        return [(int(vals[j]), counts[j] / total) for j in order]

    def read(self):
        frame = self.image.read()
        if frame is None:
            return None
        m = self.mask.read()
        if m is None:
            return frame
        if m.shape[:2] != frame.shape[:2]:
            m = cv2.resize(m, (frame.shape[1], frame.shape[0]),
                           interpolation=cv2.INTER_NEAREST)
        return cv2.addWeighted(frame, 1.0 - self.alpha, m, self.alpha, 0.0)

    def label(self):
        return self._label

    def release(self):
        for s in (self.image, self.mask):
            try:
                s.release()
            except Exception:                    # noqa: BLE001
                pass


class CameraWindow(QWidget):
    def __init__(self, device, width, height, fps,
                 mask_topic="", mask_alpha=0.45, seg_image_topic=""):
        super().__init__()
        self.setWindowTitle("UGV — camera")
        self.resize(1080, 720)
        self.setStyleSheet(f"background:{BG.name()};")

        # A LIST, not one. Comma-separated on the command line or in the box:
        #   0,2            two devices
        #   /ugv/cam/front/image_raw,/ugv/cam/left/image_raw
        # Four fit in a 2x2; more than that and each cell is too small to read.
        self.sources = [d.strip() for d in str(device).split(",") if d.strip()]
        self.device = self.sources[0] if self.sources else "0"
        self.caps = []
        self.cap = None
        self.frames = 0
        self.rate_window = []
        self.switch_error = None

        # The segmentation mask, blended over the first cell. On its own the
        # mask is an unreadable grey rectangle; over the image it came from it
        # is the only way to see whether the model calls the road road.
        self.mask_alpha = float(mask_alpha)
        self.mask_topic = mask_topic
        # The image the mask belongs to. The segmentation node consumes the
        # front camera, so painting its output over anything else would be a
        # lie — a convincing one, because it would still line up.
        self.seg_image_topic = seg_image_topic or "/ugv/cam/front/image_raw"
        # SegFormer's own 150 classes, and the two-value collapse the costmap
        # uses. Separate cells, because they answer different questions.
        self.classes_topic = (mask_topic.rsplit("/", 1)[0] + "/classes"
                              if mask_topic else "")
        self.mask_source = None


        self.videos = []
        self.grid = QGridLayout()
        self.grid.setSpacing(4)
        self.grid.setContentsMargins(0, 0, 0, 0)
        self.video = None          # set by rebuild_grid
        self.status = QLabel()
        self.status.setStyleSheet(
            f"background:{PANEL.name()};color:{INK.name()};"
            "padding:8px;font-size:11pt;")
        self.status.setTextFormat(Qt.RichText)

        # ── The picker: which camera, then which views of it ────────────
        # A camera is a thing; raw, segmentation and drivable are three ways of
        # looking at the SAME thing. Listing them side by side as if they were
        # peers is what made "segmentation" always mean the front camera no
        # matter which one was ticked.
        #
        # So: one dropdown for the camera, three boxes for the views. Changing
        # either rearranges the grid at once — one view fills the window, two
        # sit side by side, three make a 2x2 with a gap.
        self.cameras = _camera_list()
        self.cam_box = QComboBox()
        self.cam_box.setStyleSheet(
            "QComboBox{background:#1b2130;color:#e2e8f0;border:1px solid #2f3a4e;"
            "border-radius:4px;padding:5px 10px;font-size:10pt;min-width:150px;}")
        for label, _dev, _topic in self.cameras:
            self.cam_box.addItem(label)
        self.cam_box.currentIndexChanged.connect(self.change_camera)

        box_css = ("QCheckBox{color:#e2e8f0;font-size:10pt;padding:4px 8px;}"
                   "QCheckBox::indicator{width:14px;height:14px;}")
        self.checks = {}
        for key, text, on in (("raw", "raw", True),
                              ("seg", "segmentation", bool(mask_topic)),
                              ("drv", "drivable", False)):
            cb = QCheckBox(text)
            cb.setStyleSheet(box_css)
            cb.setChecked(on)
            cb.setEnabled(key == "raw" or bool(mask_topic))
            cb.stateChanged.connect(self.apply_selection)
            self.checks[key] = cb

        cam_label = QLabel("camera")
        cam_label.setStyleSheet(f"color:{MUTED.name()};font-size:10pt;")
        view_label = QLabel("show")
        view_label.setStyleSheet(f"color:{MUTED.name()};font-size:10pt;")

        bar = QHBoxLayout()
        # 12 on the left, not 8: the label sat flush against the window edge and
        # its first character was clipped.
        bar.setContentsMargins(12, 8, 12, 4)
        bar.addWidget(cam_label)
        bar.addWidget(self.cam_box)
        bar.addSpacing(16)
        bar.addWidget(view_label)
        for key in ("raw", "seg", "drv"):
            bar.addWidget(self.checks[key])
        bar.addStretch(1)

        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)
        root.addLayout(bar)
        root.addLayout(self.grid, 1)
        root.addWidget(self.status)

        self.width_req, self.height_req, self.fps_req = width, height, fps
        # Select the camera the command line asked for, then let the picker
        # decide everything else — one code path for the first frame and for
        # every change after it.
        # Match on any of the three ways a camera can be named on the command
        # line: its label, its device, or its topic. Matching only one of them
        # meant --device 2 --topic .../index_2/... opened on camera 0, because
        # `source` had already collapsed to the topic and the topic was compared
        # against the device.
        wanted = {str(device), str(device).split(",")[0]}
        picked = 0
        for i, (lbl, dev, topic) in enumerate(self.cameras):
            if wanted & {lbl, dev, topic}:
                picked = i
                break
        self.cam_box.setCurrentIndex(picked)
        # AT STARTUP TOO, not only on change. setCurrentIndex fires
        # currentIndexChanged only when the index actually moves, so opening on
        # camera 0 — the default — left the segmentation node wherever it was.
        # It had been pointed at camera 2 by an earlier command, and the viewer
        # cheerfully painted camera 2's mask over camera 0's picture: an indoor
        # wall reported as 43% tree, lining up perfectly.
        self.change_camera()

        t = QTimer(self)
        t.timeout.connect(self.tick)
        # 60 Hz, not fps*1.5. The old rate was derived from the REQUESTED
        # camera fps, so a 30 fps camera was polled 45 times a second — and a
        # topic arriving at 45 Hz was sampled slower than it published, which
        # shows up as lag and as dropped frames that were never late.
        # Polling costs nothing when there is no new frame: read() returns the
        # last one.
        t.start(16)

    def current_camera(self):
        i = max(0, min(self.cam_box.currentIndex(), len(self.cameras) - 1))
        return self.cameras[i]

    def change_camera(self, *_):
        """A different camera. The model follows it."""
        _label, _dev, topic = self.current_camera()

        # Tell the segmentation node to segment THIS camera. Without it the
        # mask keeps arriving from whichever camera the node started on, and
        # painting it over a different one lines up perfectly and is a lie.
        if self.mask_topic and topic:
            self.set_segmentation_camera(topic)
        self.apply_selection()

    def set_segmentation_camera(self, topic):
        """Set the segmentation node's input_topic, live."""
        if topic == getattr(self, "_seg_requested", None):
            return
        self._seg_requested = topic
        try:
            import rclpy
            from rclpy.parameter import Parameter
            from rcl_interfaces.srv import SetParameters
            from rcl_interfaces.msg import Parameter as ParamMsg, ParameterValue, ParameterType
            if not rclpy.ok():
                rclpy.init(args=None)
            from rclpy.node import Node
            n = Node("ugv_camera_gui_param")
            cli = n.create_client(SetParameters, "/segmentation_node/set_parameters")
            if not cli.wait_for_service(timeout_sec=2.0):
                # SAY SO. A silent failure here means the mask keeps coming
                # from the camera the node started on while the picture beside
                # it changed — the two line up perfectly and the result is a
                # lie you cannot see.
                self.switch_error = (
                    "cannot reach the segmentation node to move it to this "
                    "camera — the mask below is from whichever camera it "
                    "started on")
                n.destroy_node()
                return
            if True:
                req = SetParameters.Request()
                req.parameters = [ParamMsg(
                    name="input_topic",
                    value=ParameterValue(type=ParameterType.PARAMETER_STRING,
                                         string_value=topic))]
                cli.call_async(req)
                # One spin is enough to put the request on the wire; the reply
                # tells us nothing we would act on.
                rclpy.spin_once(n, timeout_sec=1.0)
            n.destroy_node()
        except Exception as exc:                 # noqa: BLE001
            # A viewer that cannot reach the node is still a useful viewer —
            # but it must not pretend the mask belongs to this camera.
            self.switch_error = (
                f"could not move segmentation to this camera: "
                f"{type(exc).__name__}. The mask below is from another one.")
        self.seg_image_topic = topic

    def apply_selection(self, *_):
        """Rebuild from the camera and the views ticked. Called on every change."""
        label, dev, topic = self.current_camera()
        want = []
        if self.checks["raw"].isChecked():
            # The topic when the capture node owns the device, the device when
            # nothing does. A V4L2 device streams to ONE process at a time.
            want.append(topic or dev)
        if self.checks["seg"].isChecked() and self.mask_topic:
            want.append("__seg__")
        if self.checks["drv"].isChecked() and self.mask_topic:
            want.append("__drivable__")

        if not want:
            for c in self.caps:
                try:
                    c.release()
                except Exception:                # noqa: BLE001
                    pass
            self.caps = []
            self.sources = []
            self.rebuild_grid(empty=f"{label}\n\nnothing ticked")
            return

        self.sources = want
        self.device = label
        self.switch_error = None
        self.open_camera()

        busy = [c.label() for c in self.caps
                if isinstance(c, DeviceSource) and c.cap is None]
        if busy:
            self.switch_error = (
                f"cannot open {', '.join(busy)} — a V4L2 device streams to ONE "
                f"process at a time and something else is holding it. Start the "
                f"capture nodes and this camera appears as a topic instead.")

    def make_source(self, name):
        """One source from one key: a device, a topic, or the blended mask."""
        if name == "__seg__":
            return BlendedSource(self.seg_image_topic, self.classes_topic,
                                 self.mask_alpha)
        if name == "__drivable__":
            return BlendedSource(self.seg_image_topic, self.mask_topic,
                                 self.mask_alpha)
        if name.startswith("/") and not name.startswith("/dev/"):
            return TopicSource(name)
        return DeviceSource(name, self.width_req, self.height_req, self.fps_req)

    def rebuild_grid(self, empty=None):
        """One cell per source. 1 fills, 2 side by side, 3-4 in a 2x2."""
        while self.grid.count():
            item = self.grid.takeAt(0)
            w = item.widget()
            if w is not None:
                w.setParent(None)
        self.videos = []
        n = max(1, len(self.sources))
        # 1 -> 1x1, 2 -> 1x2, 3-4 -> 2x2, more -> as square as it goes.
        cols = 1 if n == 1 else (2 if n <= 4 else int(math.ceil(math.sqrt(n))))
        for i in range(n):
            v = VideoWidget()
            self.videos.append(v)
            self.grid.addWidget(v, i // cols, i % cols)
        self.video = self.videos[0]
        if empty is not None:
            self.videos[0].set_frame(None, (), placeholder=empty)

    def open_camera(self):
        # RELEASE EVERY OLD SOURCE FIRST. Leaving one open holds a V4L2 device
        # that nothing is showing any more — the camera stays lit, the next
        # process that wants it fails, and from the outside the GUI looks like
        # it is still using a camera it dropped.
        for c in self.caps:
            try:
                c.release()
            except Exception:                    # noqa: BLE001
                pass
        self.caps = []

        self.rebuild_grid()
        for name in self.sources:
            self.caps.append(self.make_source(name))
        self.cap = self.caps[0] if self.caps else None
        self.frames = 0
        self.rate_window = []

    def tick(self):
        if not self.caps:
            # Do NOT reopen. Nothing selected is a state to stay in — reopening
            # here overwrote the "nothing selected" message with a camera error
            # every frame, and quietly re-acquired a device the user had just
            # unticked.
            return

        first = None
        first_dets = ()
        any_frame = False
        for i, cap in enumerate(self.caps):
            frame = cap.read()
            if frame is None:
                if i < len(self.videos):
                    self.videos[i].set_frame(
                        None, (), placeholder=f"{cap.label()}\n\nno frames")
                continue
            any_frame = True

            dets = []

            if i < len(self.videos):
                self.videos[i].set_frame(frame, dets)
            if i == 0:
                first, first_dets = frame, dets

        if not any_frame:
            self.update_status(None)
            return

        self.frames += 1
        now = time.monotonic()
        self.rate_window.append(now)
        while self.rate_window and now - self.rate_window[0] > 3.0:
            self.rate_window.pop(0)
        self.update_status(first, first_dets)

    def hz(self):
        if len(self.rate_window) < 2:
            return 0.0
        span = self.rate_window[-1] - self.rate_window[0]
        return (len(self.rate_window) - 1) / span if span > 0 else 0.0

    def update_status(self, frame, dets=()):
        def chip(label, value, colour="#e2e8f0"):
            return (f'<span style="color:#818fa5">{label}</span> '
                    f'<span style="color:{colour};font-weight:600">{value}</span>')

        if frame is None:
            if self.switch_error:
                self.status.setText(
                    f'<span style="color:#f87171;font-weight:600">BUSY</span>'
                    f' — {self.switch_error}')
                return
            src = str(self.device)
            if src.startswith("/") and not src.startswith("/dev/"):
                hint = ("nothing published there yet. Is the capture node "
                        "running?  ./scripts/run/module/camera_segmentation.sh")
            else:
                hint = ("which ones can capture?  "
                        "./scripts/run/module/camera_segmentation.sh --list")
            self.status.setText(
                f'<span style="color:#f87171;font-weight:600">NO FRAMES</span>'
                f' — {src} — {hint}')
            return

        h, w = frame.shape[:2]
        hz = self.hz()

        # The legend. Colours with no names are decoration; these are the
        # classes actually on screen, biggest area first, in the same colours
        # the overlay uses.
        legend = ""
        for cap in self.caps:
            if isinstance(cap, BlendedSource) and not cap.mask.binary:
                bits = []
                for cls, frac in cap.top_classes():
                    b, g_, r = (int(v) for v in MaskSource.PALETTE[cls])
                    name = LABELS.get(cls, str(cls))
                    bits.append(
                        f'<span style="color:rgb({r},{g_},{b});font-weight:600">'
                        f'&#9632;</span> {name} {frac*100:.0f}%')
                if bits:
                    legend = " &nbsp; ".join(bits)
                break

        parts = [chip("device", str(self.device)),
                 chip(" ", f"{w}×{h}"),
                 chip("rate", f"{hz:.1f} Hz",
                      "#4ade80" if hz > 10 else "#facc15"),
                 ]
        text = " &nbsp; ".join(parts)
        if legend:
            text += "<br>" + legend
        self.status.setText(text)

    def closeEvent(self, e):
        for c in self.caps:
            try:
                c.release()
            except Exception:                    # noqa: BLE001
                pass
        super().closeEvent(e)


def _image_topics():
    """Live sensor_msgs/Image topics, newest graph state.

    These belong in the picker ahead of /dev/video*, because on a running
    vehicle the capture nodes OWN the devices. A V4L2 device streams to one
    process at a time, so picking /dev/video0 here while ugv_camera holds it
    cannot work — it fails, the old source is already gone, and the last frame
    sits on screen looking frozen.
    """
    try:
        import rclpy
        from rclpy.node import Node
    except Exception:                       # noqa: BLE001 — no ROS, no topics
        return []
    own = False
    try:
        if not rclpy.ok():
            rclpy.init(args=None)
            own = True
        node = Node("ugv_camera_gui_probe")
        # SPIN FIRST. A node that has just been created sees an empty graph —
        # discovery takes a second or so — and reading it immediately returns
        # nothing at all. That is how the picker ended up offering raw devices
        # the capture nodes were already holding: no topics were found, so it
        # fell back to /dev, which cannot be opened twice, and every cell said
        # "no frames" next to a camera that was publishing perfectly.
        import time as _t
        deadline = _t.monotonic() + 2.5
        names = []
        while _t.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            names = [n for n, types in node.get_topic_names_and_types()
                     if "sensor_msgs/msg/Image" in types]
            if names:
                break
        node.destroy_node()
        if own:
            rclpy.shutdown()
        return sorted(names)
    except Exception:                       # noqa: BLE001
        return []


def _capture_devices():
    """Only the nodes that can actually capture — a UVC webcam also registers a
    metadata node that fails to open with the same message a missing camera
    gives."""
    try:
        sys.path.insert(0, os.path.join(
            os.path.dirname(os.path.abspath(__file__)),
            "..", "..", "src", "high_level", "sensing", "ugv_camera", "scripts"))
        from v4l2_devices import v4l2_probe
        import glob
        out = []
        for path in sorted(glob.glob("/dev/video*")):
            info = v4l2_probe(path)
            if info and info[1]:
                out.append("".join(c for c in path if c.isdigit()))
        return out or ["0"]
    except Exception:                       # noqa: BLE001
        return ["0"]



def _camera_list():
    """Every camera, once, with both ways of reaching it.

    Returns (label, device, topic). A UVC camera registers two /dev/video nodes
    and only one captures; the capture nodes name them front, left, right, rear
    in the order they were launched. Both routes reach the same sensor, so they
    belong on ONE row — offering them separately is two names for one thing and
    invites picking the one that is already held.
    """
    devs = _capture_devices()
    live = set(_image_topics())
    out = []
    for dev in devs:
        # ALWAYS name the topic, whether or not discovery has seen it yet.
        #
        # Testing `candidate in live` looked careful and was the bug: a node
        # that has just started sees an empty graph for a second or so, so every
        # camera came back with no topic. The viewer then opened the raw device
        # instead — and because the topic was empty it never told the
        # segmentation node to follow, so picking camera 2 gave camera 2's
        # picture beside camera 0's mask.
        #
        # index_<n>: a topic name token may not start with a digit, so the
        # capture nodes prefix it. The index is still the whole name, and it is
        # derivable — there is nothing to look up and nothing to race.
        out.append((str(dev), dev, f"/ugv/cam/index_{dev}/image_raw"))
    # Cameras with no local device: another machine's, or a bag.
    #
    # ONLY under /ugv/cam/. Every sensor_msgs/Image on the graph used to land
    # here, so the camera picker offered /ugv/segmentation/classes and
    # /ugv/segmentation/mask as if they were cameras — they are outputs OF a
    # camera, and picking one asks the viewer to segment a segmentation.
    for t in sorted(live):
        if not t.startswith("/ugv/cam/"):
            continue
        if not any(t == c[2] for c in out):
            label = t.replace("/ugv/cam/index_", "").replace("/ugv/cam/", "") \
                     .replace("/image_raw", "")
            out.append((label, "", t))
    return out or [("0", "0", "")]

def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--device", default="0",
                    help="index, /dev path, or a COMMA-SEPARATED list for a "
                         "grid: 0,2 or /ugv/cam/front/image_raw,/ugv/cam/left/"
                         "image_raw")
    ap.add_argument("--topic", default="",
                    help="subscribe to a ROS 2 image topic instead of opening "
                         "the device — use this when the capture node is "
                         "running, since a V4L2 device streams to one process "
                         "at a time")
    ap.add_argument("--mask", default="",
                    help="a segmentation mask topic to blend over the first "
                         "camera, e.g. /ugv/segmentation/mask")
    ap.add_argument("--mask-alpha", type=float, default=0.45,
                    help="how strongly the mask is blended, 0-1")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--list", action="store_true",
                    help="which /dev/video* can capture, then exit")
    args = ap.parse_args()

    if args.list:
        print("capture-capable devices:", ", ".join(_capture_devices()))
        return 0

    _fix_qt_plugin_path()

    app = QApplication(sys.argv)
    # --topic wins: it is the explicit request to subscribe rather than open.
    source = args.topic or args.device
    win = CameraWindow(source, args.width, args.height, args.fps,
                       mask_topic=args.mask, mask_alpha=args.mask_alpha,
                       seg_image_topic=args.topic or "")
    win.show()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
