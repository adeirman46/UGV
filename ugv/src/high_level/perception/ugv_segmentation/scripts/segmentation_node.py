#!/usr/bin/env python3
"""Node 4 — SegFormer-B0, or whatever segmentation engine you point it at.

    ros2 run ugv_segmentation segmentation_node.py --ros-args -p engine_path:=seg.engine

In: `sensor_msgs/Image` from the front camera.
Out: `sensor_msgs/Image`, mono8 — 0 where the ground is drivable, 255 where it
is not.

TWO CATEGORIES, NOT 150. The costmap only needs "can I drive here", and
collapsing the classes here rather than downstream means the projection and the
costmap never have to know what ADE20K is.

ANYTHING UNRECOGNISED IS AN OBSTACLE. That default is the right way round: a
thing in the path the model has never seen should stop the vehicle, not be
driven over.

Backends, in order of preference:
  TensorRT  the vehicle. 6-8 ms for B0 at 640x360 on a Jetson's tensor cores.
  onnxruntime  a laptop. Slower, and enough to develop against.
  neither   publishes an ALL-OBSTACLE mask and says so on /diagnostics.

The last one is deliberate. A segmentation node that fails to start takes the
camera layer with it and the vehicle plans as if the camera does not exist;
one that says "I cannot see, treat everything as blocked" fails safe and is
visible in one line of `ros2 topic echo /diagnostics`.
"""

import os
import sys
import time

import cv2
import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from sensor_msgs.msg import CompressedImage, Image


def _ade20k_palette():
    """150 distinct colours, generated rather than typed out.

    The same golden-ratio walk the desktop viewer uses, so a class is the same
    colour on the tablet as it is in camera_gui — an operator comparing the two
    should not have to translate.
    """
    import colorsys
    out = np.zeros((256, 3), dtype=np.uint8)
    for i in range(256):
        h = (i * 0.61803398875) % 1.0
        v = 0.75 + 0.25 * ((i // 3) % 2)
        r, g, b = colorsys.hsv_to_rgb(h, 0.72, v)
        out[i] = (int(b * 255), int(g * 255), int(r * 255))   # BGR
    return out


PALETTE = _ade20k_palette()


def sensor_qos(depth=1):
    """Best-effort, depth 1: the LATEST frame wins.

    A segmentation running slower than the camera must DROP frames, not queue
    them. A queued frame is an answer about where things were, presented as
    where they are — and the costmap it feeds puts obstacles where the vehicle
    has already driven.
    """
    return QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                      history=QoSHistoryPolicy.KEEP_LAST, depth=depth,
                      durability=QoSDurabilityPolicy.VOLATILE)


class Backend:
    """What every backend must provide: sizes in, a class-id map out."""
    name = "none"

    def infer(self, bgr):
        raise NotImplementedError


class TensorRtBackend(Backend):
    name = "tensorrt"

    def __init__(self, engine_path, width, height):
        import tensorrt as trt
        import pycuda.autoinit  # noqa: F401 — creates the CUDA context
        import pycuda.driver as cuda

        self.cuda = cuda
        logger = trt.Logger(trt.Logger.WARNING)
        with open(engine_path, "rb") as f, trt.Runtime(logger) as rt:
            self.engine = rt.deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError(
                f"{engine_path} did not deserialise. A TensorRT engine is built "
                f"for ONE GPU architecture and ONE TensorRT version — an engine "
                f"from another machine will not load here. Rebuild it: "
                f"trtexec --onnx=model.onnx --saveEngine={engine_path} --fp16")
        self.context = self.engine.create_execution_context()
        self.width, self.height = width, height

        self.in_name = self.engine.get_tensor_name(0)
        self.out_name = self.engine.get_tensor_name(1)
        out_shape = tuple(self.context.get_tensor_shape(self.out_name))
        self.out_shape = out_shape

        in_bytes = int(np.prod((1, 3, height, width))) * 4
        out_bytes = int(np.prod(out_shape)) * 4
        self.d_in = cuda.mem_alloc(in_bytes)
        self.d_out = cuda.mem_alloc(out_bytes)
        self.h_out = np.empty(out_shape, dtype=np.float32)
        self.stream = cuda.Stream()

    def infer(self, bgr):
        blob = self._preprocess(bgr)
        self.cuda.memcpy_htod_async(self.d_in, blob, self.stream)
        self.context.set_tensor_address(self.in_name, int(self.d_in))
        self.context.set_tensor_address(self.out_name, int(self.d_out))
        self.context.execute_async_v3(self.stream.handle)
        self.cuda.memcpy_dtoh_async(self.h_out, self.d_out, self.stream)
        self.stream.synchronize()
        return _logits_to_classes(self.h_out)

    def _preprocess(self, bgr):
        return _preprocess(bgr, self.width, self.height)


class OnnxBackend(Backend):
    name = "onnxruntime"

    def __init__(self, model_path, width, height):
        import onnxruntime as ort
        providers = [p for p in ("CUDAExecutionProvider", "CPUExecutionProvider")
                     if p in ort.get_available_providers()]
        self.session = ort.InferenceSession(model_path, providers=providers)
        self.name = f"onnxruntime/{self.session.get_providers()[0][:4].lower()}"
        self.input_name = self.session.get_inputs()[0].name
        self.width, self.height = width, height

    def infer(self, bgr):
        blob = _preprocess(bgr, self.width, self.height)
        out = self.session.run(None, {self.input_name: blob})[0]
        return _logits_to_classes(out)


# ── Shared pre/post ─────────────────────────────────────────────────────────

#: ImageNet statistics. SegFormer is trained with them; feeding raw 0..1 gives a
#: model that runs, produces a mask, and is wrong in a way nothing reports.
_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
_STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)


def _preprocess(bgr, width, height):
    img = cv2.resize(bgr, (width, height), interpolation=cv2.INTER_LINEAR)
    rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    rgb = (rgb - _MEAN) / _STD
    return np.ascontiguousarray(rgb.transpose(2, 0, 1)[None])


def _logits_to_classes(out):
    """Class ids from whatever the engine returned.

    A model exported with the argmax inside gives [1, h, w] (or [h, w]) of ids
    already — nothing to do. An older export gives [1, C, h, w] logits, and
    reducing those here costs 185 ms for 150 channels at 640x360, six times the
    28 ms the network itself takes. Both are accepted; only one is fast, and
    re-exporting is the fix:
        ./scripts/setup/assets/fetch_models.sh --segformer
    """
    arr = np.squeeze(out, 0) if out.ndim == 4 else out
    # Already reduced: [1, h, w] or [h, w].
    if arr.ndim == 2:
        return arr.astype(np.int32)
    if arr.ndim == 3 and arr.shape[0] == 1:
        return arr[0].astype(np.int32)
    return np.argmax(arr, axis=0).astype(np.int32)


class SegmentationNode(Node):
    def __init__(self):
        super().__init__("segmentation_node")

        self.declare_parameter("engine_path", "")
        self.declare_parameter("input_topic", "/ugv/cam/front/image_raw")
        self.declare_parameter("mask_topic", "/ugv/segmentation/mask")
        self.declare_parameter("overlay_topic", "/ugv/segmentation/overlay")
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 360)
        self.declare_parameter("publish_overlay", False)
        self.declare_parameter("classes_topic", "/ugv/segmentation/classes")
        self.declare_parameter("traversable_classes", [3, 6, 11, 13, 29, 46, 52, 91, 94])

        g = self.get_parameter
        self.width = int(g("width").value)
        self.height = int(g("height").value)
        self.publish_overlay = bool(g("publish_overlay").value)
        self.traversable = set(int(c) for c in g("traversable_classes").value)

        self.backend = self._make_backend(g("engine_path").value)
        self.infer_ms = 0.0
        self.frames = 0
        self.rate = []

        qos = sensor_qos()
        self.pub_mask = self.create_publisher(Image, g("mask_topic").value, qos)

        # The model's OWN output, uncollapsed. /ugv/segmentation/mask is two
        # values because that is all the costmap needs; this is the 150 ADE20K
        # class ids SegFormer actually predicts.
        #
        # Both, not one or the other. The binary mask is what the vehicle
        # drives on and must stay cheap and unambiguous; the class map is what
        # you look at when deciding whether the collapse is right, and what any
        # future tuning of traversable_classes has to be judged against. Reading
        # the first to debug the second is guesswork — every pixel looks the
        # same shade of wrong.
        self.pub_classes = self.create_publisher(
            Image, g("classes_topic").value, qos)
        self.pub_overlay = (self.create_publisher(Image, g("overlay_topic").value, qos)
                            if self.publish_overlay else None)

        # ── What the tablet can actually be shown ─────────────────────────────
        #
        # /classes and /mask are raw Image: 640x360 of mono8 is 230 kB a frame,
        # and at 15 Hz that is 27 Mbit/s against a Starlink uplink of 1.5-2.5.
        # They are for a machine on the vehicle, not for a link to an operator.
        #
        # These two are the same information as a JPEG, ~20 kB, and they are what
        # the console offers as its "segmentation" and "drivable" views.
        self.jpeg_quality = int(self.declare_parameter("jpeg_quality", 30).value)
        self.pub_seg_jpg = self.create_publisher(
            CompressedImage, g("overlay_topic").value + "/compressed", qos)
        self.pub_drv_jpg = self.create_publisher(
            CompressedImage, "/ugv/segmentation/drivable/compressed", qos)
        self.pub_diag = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        # input_topic is CHANGEABLE AT RUNTIME. One engine instance segments one
        # stream, so "which camera" is a live question — the viewer offers a
        # camera picker and expects the model to follow it, and restarting the
        # node to answer would drop the map layer with it.
        self._qos = qos
        self._sub = None
        self.set_input_topic(g("input_topic").value)
        self.add_on_set_parameters_callback(self._on_params)
        self.create_timer(1.0, self.publish_diagnostics)

        self.get_logger().info(
            f"backend={self.backend.name}  {self.width}x{self.height}  "
            f"traversable={sorted(self.traversable)}")

    def _make_backend(self, path):
        if not path:
            self.get_logger().warn(
                "no engine_path — every pixel will be reported as an OBSTACLE. "
                "That is the safe direction, and it means the camera layer "
                "blocks everything until a model is given.")
            return Backend()

        if not os.path.exists(path):
            self.get_logger().error(f"{path} does not exist — failing safe")
            return Backend()

        if path.endswith(".engine") or path.endswith(".plan"):
            try:
                return TensorRtBackend(path, self.width, self.height)
            except Exception as exc:            # noqa: BLE001
                self.get_logger().error(f"TensorRT: {exc}")
                return Backend()
        try:
            return OnnxBackend(path, self.width, self.height)
        except Exception as exc:                # noqa: BLE001
            self.get_logger().error(f"onnxruntime: {exc}")
            return Backend()

    def set_input_topic(self, topic):
        """Point the model at a different camera, without a restart."""
        if self._sub is not None:
            self.destroy_subscription(self._sub)
        self._sub = self.create_subscription(Image, topic, self.on_image,
                                             self._qos)
        self.input_topic = topic
        self.get_logger().info(f"segmenting {topic}")

    def _on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for prm in params:
            if prm.name == "input_topic" and prm.value:
                # Re-subscribing here rather than in a timer keeps the change
                # atomic: the old subscription is gone before the new one can
                # deliver, so no frame is ever processed against the wrong
                # camera's mask.
                self.set_input_topic(prm.value)
        return SetParametersResult(successful=True)

    def on_image(self, msg):
        if msg.encoding not in ("bgr8", "rgb8"):
            return
        frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        if msg.encoding == "rgb8":
            frame = frame[:, :, ::-1]

        t0 = time.monotonic()
        classes = None          # bound only when inference actually ran
        if isinstance(self.backend, Backend) and self.backend.name == "none":
            # Fail safe: everything is an obstacle.
            mask = np.full((self.height, self.width), 255, np.uint8)
        else:
            try:
                classes = self.backend.infer(frame)
            except Exception as exc:            # noqa: BLE001
                self.get_logger().error(f"inference failed: {exc}", once=True)
                mask = np.full((self.height, self.width), 255, np.uint8)
            else:
                # 0 traversable, 255 obstacle. Built by listing what IS drivable,
                # so a class nobody thought about lands on the safe side.
                drivable = np.isin(classes, list(self.traversable))
                mask = np.where(drivable, 0, 255).astype(np.uint8)
                if mask.shape != (self.height, self.width):
                    mask = cv2.resize(mask, (self.width, self.height),
                                      interpolation=cv2.INTER_NEAREST)

        self.infer_ms += 0.2 * ((time.monotonic() - t0) * 1000.0 - self.infer_ms)
        self.frames += 1
        now = time.monotonic()
        self.rate.append(now)
        while self.rate and now - self.rate[0] > 3.0:
            self.rate.pop(0)

        out = Image()
        # The CAMERA's stamp, not now(). Stamping with the moment inference
        # finished shifts everything forward in time by the inference latency,
        # and anything transforming it through TF then does so at the wrong
        # instant.
        out.header = msg.header
        out.height, out.width = mask.shape
        out.encoding = "mono8"
        out.is_bigendian = 0
        out.step = out.width
        out.data = mask.tobytes()
        self.pub_mask.publish(out)

        # The raw class ids, alongside the collapse. mono8 holds 0-255 and
        # ADE20K has 150, so the ids travel unchanged — no scaling, no palette,
        # nothing to undo at the other end.
        #
        # Both topics, not one: `mask` is what the costmap drives on and must
        # stay two values; `classes` is what the model actually predicted, and
        # it is the only thing traversable_classes can be judged against. Tuning
        # the collapse by staring at the collapse is guesswork.
        if classes is not None:
            cls_img = np.asarray(classes)
            if cls_img.shape != (self.height, self.width):
                cls_img = cv2.resize(cls_img.astype(np.uint8),
                                     (self.width, self.height),
                                     interpolation=cv2.INTER_NEAREST)
            cls = Image()
            cls.header = msg.header
            cls.height, cls.width = cls_img.shape[:2]
            cls.encoding = "mono8"
            cls.is_bigendian = 0
            cls.step = cls.width
            cls.data = np.ascontiguousarray(cls_img.astype(np.uint8)).tobytes()
            self.pub_classes.publish(cls)

        small = None
        if self.pub_overlay is not None:
            small = cv2.resize(frame, (self.width, self.height))
            tint = small.copy()
            tint[mask == 0] = (0.55 * tint[mask == 0] +
                               0.45 * np.array([60, 200, 90])).astype(np.uint8)
            ov = Image()
            ov.header = msg.header
            ov.height, ov.width = tint.shape[:2]
            ov.encoding = "bgr8"
            ov.step = ov.width * 3
            ov.data = np.ascontiguousarray(tint).tobytes()
            self.pub_overlay.publish(ov)

        # ── The two views the console can ask for ─────────────────────────────
        #
        # Encoded ONLY when somebody is subscribed. A JPEG of this size costs a
        # couple of milliseconds, which is a third of the model's own 6.5 ms —
        # paying it on every frame for a topic nobody is watching would be the
        # most expensive thing this node does.
        want_seg = self.pub_seg_jpg.get_subscription_count() > 0
        want_drv = self.pub_drv_jpg.get_subscription_count() > 0
        if want_seg or want_drv:
            if small is None:
                small = cv2.resize(frame, (self.width, self.height))

            if want_seg and classes is not None:
                ids = np.asarray(classes)
                if ids.shape[:2] != (self.height, self.width):
                    ids = cv2.resize(ids.astype(np.uint8),
                                     (self.width, self.height),
                                     interpolation=cv2.INTER_NEAREST)
                # Blended, not replaced. A flat colour map is unreadable on a
                # moving vehicle — the operator needs to see the scene the
                # classes are being claimed about.
                colour = PALETTE[ids.astype(np.uint8)]
                self._publish_jpeg(
                    self.pub_seg_jpg,
                    cv2.addWeighted(small, 0.45, colour, 0.55, 0.0),
                    msg.header)

            if want_drv:
                # Green where it may drive, red where it may not. Two colours,
                # because this is the view an operator glances at rather than
                # studies, and the binary mask is exactly what the vehicle acts
                # on — showing anything else here would be showing a different
                # decision from the one being made.
                drv = small.copy()
                free = mask == 0
                drv[free] = (0.55 * drv[free] +
                             0.45 * np.array([90, 220, 90])).astype(np.uint8)
                drv[~free] = (0.70 * drv[~free] +
                              0.30 * np.array([60, 60, 235])).astype(np.uint8)
                self._publish_jpeg(self.pub_drv_jpg, drv, msg.header)

    def _publish_jpeg(self, pub, bgr, header):
        ok, buf = cv2.imencode(".jpg", bgr,
                               [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
        if not ok:
            return
        cm = CompressedImage()
        cm.header = header
        cm.format = "jpeg"
        cm.data = buf.tobytes()
        pub.publish(cm)

    def publish_diagnostics(self):
        hz = 0.0
        if len(self.rate) > 1:
            span = self.rate[-1] - self.rate[0]
            hz = (len(self.rate) - 1) / span if span > 0 else 0.0

        st = DiagnosticStatus()
        st.name = "segmentation"
        st.hardware_id = self.backend.name
        if self.backend.name == "none":
            st.level = DiagnosticStatus.ERROR
            st.message = "no model — everything is reported as an obstacle"
        elif hz < 5.0:
            st.level = DiagnosticStatus.WARN
            st.message = f"{hz:.1f} Hz — the camera layer is stale"
        else:
            st.level = DiagnosticStatus.OK
            st.message = f"{hz:.1f} Hz, {self.infer_ms:.1f} ms"
        st.values = [
            KeyValue(key="backend", value=self.backend.name),
            KeyValue(key="rate_hz", value=f"{hz:.1f}"),
            KeyValue(key="inference_ms", value=f"{self.infer_ms:.1f}"),
            KeyValue(key="frames", value=str(self.frames)),
        ]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [st]
        self.pub_diag.publish(arr)


def main():
    rclpy.init()
    node = SegmentationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
