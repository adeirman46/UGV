#!/usr/bin/env python3
"""One camera, captured with OpenCV and published to ROS 2.

    ros2 run ugv_camera capture_node.py --ros-args -p device:=0

One node per camera. Four cameras is four nodes, which `cameras.launch.py`
starts for you — not one node with four capture loops, because a USB camera that
hangs takes its whole process down with it, and one hung camera must not stop the
other three.

Publishes, under the node's own namespace:

    <name>/image_raw     sensor_msgs/Image     bgr8
    <name>/camera_info   sensor_msgs/CameraInfo
    /diagnostics         diagnostic_msgs/DiagnosticArray

No cv_bridge. The Image message is built directly from the numpy buffer — it is
six fields and a memcpy, and cv_bridge is the single most common reason a working
camera node fails to start on a machine where OpenCV and ROS were installed from
different places.
"""

import os
import sys
import time

import cv2
import numpy as np

try:
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from rclpy.node import Node
    from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                           QoSReliabilityPolicy)
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image
except ImportError as exc:
    # Almost always ONE cause, and the twenty-line traceback names everything
    # except it: the interpreter running this is not the one ROS was built for.
    # `#!/usr/bin/env python3` picks whatever is first on PATH, and on a machine
    # with conda or pyenv that is not /usr/bin/python3. ROS's C extensions are
    # compiled for exactly one minor version and will not load into another.
    sys.stderr.write(
        f"\ncannot import ROS 2 Python: {exc}\n\n"
        f"  running under : {sys.executable} ({sys.version.split()[0]})\n"
        f"  ROS expects   : /usr/bin/python3\n\n"
        f"If those differ, that is the problem — conda or pyenv is ahead of\n"
        f"/usr/bin on PATH. Inside the container they cannot differ, which is\n"
        f"where this is meant to run:\n"
        f"    ./scripts/ugv.sh run/module/camera.sh\n\n"
        f"To list cameras without ROS at all:\n"
        f"    ./scripts/run/module/camera.sh --list\n")
    sys.exit(1)

# Same directory, whether run from the source tree or from lib/ugv_camera after
# install. Kept separate because it must stay importable with nothing else
# available — see its docstring.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from v4l2_devices import list_devices, v4l2_probe  # noqa: E402


def sensor_qos(depth: int = 1) -> QoSProfile:
    """Best-effort, depth 1: the LATEST frame wins.

    A camera is a sampled signal, not a message queue. If a subscriber is slower
    than the frame rate the right thing is to drop frames, not to queue them — a
    detector fed a queued frame is answering a question about where things were a
    second ago and presenting it as now.
    """
    return QoSProfile(
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=depth,
        durability=QoSDurabilityPolicy.VOLATILE,
    )



def resolve_url(url: str) -> str:
    """package://pkg/rel, file:///abs, or a plain path -> a filesystem path."""
    if url.startswith("package://"):
        from ament_index_python.packages import get_package_share_directory
        pkg, _, rel = url[len("package://"):].partition("/")
        return os.path.join(get_package_share_directory(pkg), rel)
    if url.startswith("file://"):
        return url[len("file://"):]
    return os.path.expanduser(url)


def load_calibration(url: str):
    """A ROS camera_info YAML -> {width, height, K, D, model, path}; None if the
    file is absent or a PLACEHOLDER (placeholder: true), which must never be
    published as if it were a measurement."""
    import yaml
    path = resolve_url(url)
    if not os.path.isfile(path):
        return None
    with open(path) as f:
        doc = yaml.safe_load(f)
    if doc.get("placeholder"):
        raise ValueError(f"{path} is a placeholder, not a calibration — "
                         "calibrate: ./scripts/run/module/camera.sh --calibrate")
    K = [float(v) for v in doc["camera_matrix"]["data"]]
    if len(K) != 9 or K[0] <= 0 or K[4] <= 0:
        raise ValueError(f"{path}: camera_matrix is not a 3x3 with positive focal lengths")
    return {"width": int(doc["image_width"]), "height": int(doc["image_height"]), "K": K,
            "D": [float(v) for v in doc.get("distortion_coefficients", {}).get("data", [])],
            "model": doc.get("distortion_model", "plumb_bob"), "path": path}

class CaptureNode(Node):
    def __init__(self) -> None:
        super().__init__("camera_capture")

        # `device` is a STRING so that both forms work: "0" for /dev/video0, and
        # "/dev/v4l/by-id/usb-..." for a path that survives a reboot. Indices are
        # assigned in enumeration order and change when you plug something in.
        self.declare_parameter("device", "0")
        self.declare_parameter("name", "cam")
        self.declare_parameter("frame_id", "")
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("fps", 30.0)
        self.declare_parameter("fourcc", "MJPG")
        self.declare_parameter("flip", False)
        self.declare_parameter("reopen_after_failures", 30)
        # Also reopen once no frame has come for this long. A stalled UVC stream makes every read wait
        # out the driver's 10 s select() timeout, so 30 failures was 5 minutes of a dead camera
        # (2026-12-13: the Arducam, moved to USB 3, gave one frame and stalled).
        self.declare_parameter("reopen_after_s", 5.0)
        self.declare_parameter("frozen_after_identical", 60)
        # The lens calibration: a ROS camera_info YAML (camera_calibration's, or
        # ugv/tools/calib/camera_intrinsics.py's), as a path or package:// URL.
        # Empty or missing = no calibration, and camera_info says so (K all zero)
        # rather than inventing one.
        self.declare_parameter("calibration", "")

        p = self.get_parameter
        self.device_str: str = p("device").value
        self.name: str = p("name").value
        self.frame_id: str = p("frame_id").value or f"{self.name}_optical_frame"
        self.width: int = int(p("width").value)
        self.height: int = int(p("height").value)
        self.fps: float = float(p("fps").value)
        self.fourcc: str = p("fourcc").value
        self.flip: bool = bool(p("flip").value)
        self.reopen_after: int = int(p("reopen_after_failures").value)
        self.reopen_after_s: float = float(p("reopen_after_s").value)
        self.frozen_after: int = int(p("frozen_after_identical").value)
        self.calibration = None
        url = p("calibration").value
        if url:
            try:
                self.calibration = load_calibration(url)
            except (OSError, ValueError, KeyError) as exc:
                self.get_logger().warn(f"calibration {url}: {exc}")
            if self.calibration is not None:
                c = self.calibration
                self.get_logger().info(
                    f"calibration: {c['model']} at {c['width']}x{c['height']} from {c['path']}")

        qos = sensor_qos()
        self.pub_image = self.create_publisher(Image, f"{self.name}/image_raw", qos)
        self.pub_info = self.create_publisher(CameraInfo, f"{self.name}/camera_info", qos)
        self.pub_diag = self.create_publisher(DiagnosticArray, "/diagnostics", 10)

        # A COMPRESSED copy, published here rather than by an image_transport
        # republish node. Two reasons, both learned the hard way:
        #
        #   * republish subscribes RELIABLE and this publishes BEST EFFORT, so
        #     they never match. ROS says so — "offering incompatible QoS. No
        #     messages will be sent to it" — and then publishes an empty topic
        #     that looks alive in `ros2 topic list`.
        #   * it is one encode instead of a serialise, a copy across the graph,
        #     and a deserialise, on a Jetson that wants the CPU elsewhere.
        #
        # This is what crosses the satellite link. image_raw is 640x480x3 at
        # 30 fps = 220 Mbit/s against a 1.5-2.5 Mbit/s uplink; forwarding it
        # would saturate the link and starve the estop.
        # See scripts/run/operate/tablet_teleop.sh.
        self.jpeg_quality = int(self.declare_parameter(
            "jpeg_quality", 30).value)
        self.publish_compressed = bool(self.declare_parameter(
            "compressed", True).value)
        self.pub_compressed = (
            self.create_publisher(
                CompressedImage, f"{self.name}/image_raw/compressed", qos)
            if self.publish_compressed else None)

        self.cap: cv2.VideoCapture | None = None
        self.consecutive_failures = 0
        self.identical_frames = 0
        self.last_digest: int | None = None
        self.frames_published = 0
        self.opened_at = 0.0
        self.last_ok = 0.0
        self.rate_window: list[float] = []
        # Backoff between OPEN ATTEMPTS. See try_open().
        self.open_backoff = 1.0
        self.next_open_at = 0.0
        self.max_open_backoff = float(self.declare_parameter(
            "reopen_max_seconds", 30.0).value)

        self.try_open()

        # Poll a little faster than the frame rate. V4L2 read() blocks until a
        # frame is ready, so this does not spin — it just avoids adding latency
        # by waiting on a timer that is slower than the camera.
        period = 1.0 / max(self.fps * 1.5, 1.0)
        self.create_timer(period, self.tick)
        self.create_timer(1.0, self.publish_diagnostics)

    # ── Opening ────────────────────────────────────────────────────────────

    def device_arg(self):
        """An index for a bare number, a path otherwise.

        cv2.VideoCapture treats an int and a str completely differently, and
        passing "0" as a string opens a FILE called "0", which fails with the
        same silence as a missing camera.
        """
        s = self.device_str.strip()
        return int(s) if s.isdigit() else s

    def open_camera(self) -> bool:
        if self.cap is not None:
            self.cap.release()
            self.cap = None

        arg = self.device_arg()
        # CAP_V4L2 explicitly. Left to choose, OpenCV may pick GStreamer, which
        # on a machine with a partial GStreamer install fails in a way that
        # reads like a missing camera.
        cap = cv2.VideoCapture(arg, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            self.explain_open_failure()
            return False

        # FOURCC BEFORE the resolution. Many USB cameras only offer their higher
        # modes in MJPG; asked for 1920x1080 while still in YUYV they silently
        # fall back to 640x480 and nothing reports it.
        if self.fourcc:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        # A driver-side buffer is latency with no benefit here: we always want
        # the newest frame, and a queued one is a stale one.
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        actual_fps = cap.get(cv2.CAP_PROP_FPS)

        # Report what the camera AGREED to, not what was asked for. A camera that
        # quietly gave 640x480 instead of 1920x1080 is the single most common
        # "why is my detector bad" cause, and it is invisible unless said out loud.
        if (actual_w, actual_h) != (self.width, self.height):
            self.get_logger().warn(
                f"asked for {self.width}x{self.height}, camera gave "
                f"{actual_w}x{actual_h} — it does not support that mode"
                + (f" in {self.fourcc}" if self.fourcc else "")
            )
        self.get_logger().info(
            f"{self.name}: {self.device_str} open at {actual_w}x{actual_h} "
            f"@ {actual_fps:.0f} fps, publishing {self.name}/image_raw"
        )

        self.width, self.height = actual_w, actual_h
        self.cap = cap
        self.consecutive_failures = 0
        self.identical_frames = 0
        self.opened_at = time.monotonic()
        return True

    def explain_open_failure(self) -> None:
        """Say WHY, once per distinct reason — not the same line 45 times a second."""
        path = self.device_str if self.device_str.startswith("/dev/") \
            else f"/dev/video{self.device_str}"
        info = v4l2_probe(path)

        if not os.path.exists(path):
            reason = (f"{path} does not exist. On the host: is it plugged in (lsusb)? "
                      f"In the container: docker-compose must bind /dev and allow "
                      f"'c 81:* rmw'.")
        elif info is None:
            reason = (f"{path} exists but cannot be queried — a permissions problem. "
                      f"Add yourself to the 'video' group, or check the container's "
                      f"device_cgroup_rules.")
        elif info[2] and not info[1]:
            # The common one, and worth naming exactly.
            reason = (f"{path} is a METADATA node, not a video one. UVC cameras "
                      f"register two devices and only the capture one produces "
                      f"frames. Run  "
                      f"./scripts/run/module/camera.sh --list  "
                      f"to see which.")
        elif not info[1]:
            reason = f"{path} ({info[0]}) does not support video capture."
        else:
            reason = (f"{path} ({info[0]}) can capture but would not open — most "
                      f"likely another process holds it. Check: fuser -v {path}")

        if reason != getattr(self, "_last_failure_reason", None):
            self.get_logger().error(reason)
            self._last_failure_reason = reason

    def try_open(self) -> bool:
        """open_camera(), but no more often than the backoff allows.

        tick() runs half again as fast as the frame rate — about 45 Hz at 30 fps
        — and when the device is gone, every one of those ticks used to call
        cv2.VideoCapture(). OpenCV logs two lines from its own C++ side on each
        failed open, BEFORE any Python here can decide not to, so
        explain_open_failure()'s careful "say it once" did nothing about the
        flood: it was never the source.

        Measured on this vehicle, one camera unplugged while running:

            594,606 lines of "can't open camera by index"
            154 MB of log in four hours, about 80 lines a second

        and the console's rosbridge, the segmentation engine and the other
        camera were all killed with SIGKILL in the end.

        A device that has gone does not come back sooner for being asked more
        often. Doubling from one second to a thirty-second ceiling still notices
        a genuine hot-plug within half a minute, and turns the flood into two
        lines a minute.
        """
        now = time.monotonic()
        # A /dev path (the by-id link): whether it exists costs nothing and logs nothing. Gone: no cv2 call at all;
        # back: open NOW, not after the backoff (2026-12-14 the camera dropped off the USB bus while driving and
        # came back, and the stack waited up to 30 s more before looking).
        path = self.device_str if isinstance(self.device_str, str) and self.device_str.startswith("/dev/") else None
        if path is not None:
            present = os.path.exists(path)
            if present and not getattr(self, "_was_present", True):
                self.get_logger().info(f"{self.name}: {path} is back: opening it")
                self.open_backoff, self.next_open_at = 1.0, 0.0
            self._was_present = present
            if not present:
                # Gone from the bus: drop the dead capture ONCE (tick() then waits here quietly) and mark a retry
                # as pending. Without this tick() read the dead device and logged "reopening" 15 times a second
                # (2026-12-14, after the camera fell off USB with error -71).
                if self.cap is not None:
                    try:
                        self.cap.release()
                    except Exception:  # noqa: BLE001 - a vanished device may refuse even that
                        pass
                    self.cap = None
                    self.get_logger().warn(f"{self.name}: {path} is gone (USB): waiting for it to come back")
                self.next_open_at = now + 1.0
                return False
        if now < self.next_open_at:
            return False
        if self.open_camera():
            self.open_backoff = 1.0
            self.next_open_at = 0.0
            return True
        self.next_open_at = now + self.open_backoff
        # Said at info, once per attempt rather than once per tick, so the log
        # shows the retry slowing down instead of a wall of identical lines.
        self.get_logger().info(
            f"{self.name}: retrying {self.device_str} in "
            f"{self.open_backoff:.0f} s")
        self.open_backoff = min(self.open_backoff * 2.0, self.max_open_backoff)
        return False

    # ── Capture ────────────────────────────────────────────────────────────

    def tick(self) -> None:
        if self.cap is None:
            self.try_open()
            return

        # Read here, in the timer, NOT in a background thread.
        #
        # A reader thread does raise the rate — cap.read() blocks for a frame
        # interval and a timer will not overlap callbacks, so reading inline
        # costs some frames. It also puts open_camera() on this thread while the
        # reader is inside read() on the same VideoCapture, and releasing a
        # capture out from under a blocked read is not something OpenCV
        # survives: the camera stops delivering and does not come back.
        #
        # A few frames per second is not worth a camera that dies on the first
        # reopen. If this needs to go faster, the fix is to make reopen safe
        # first — not to overlap them and hope.
        ok, frame = self.cap.read()
        if not ok or frame is None:
            self.consecutive_failures += 1
            since = time.monotonic() - max(self.last_ok, self.opened_at)
            stalled = self.reopen_after_s > 0 and since >= self.reopen_after_s
            if self.consecutive_failures >= self.reopen_after or stalled:
                # try_open, not open_camera: a failed reopen leaves
                # consecutive_failures above the threshold, so this branch is
                # taken on EVERY tick from then on. That is the second half of
                # the flood — the first is the cold-start path in tick().
                if self.next_open_at == 0.0:
                    self.get_logger().warn(
                        f"{self.consecutive_failures} failed reads, no frame for {since:.0f} s — "
                        f"reopening '{self.device_str}'"
                    )
                self.try_open()
            return

        self.consecutive_failures = 0
        now = time.monotonic()
        self.last_ok = now
        self.rate_window.append(now)
        cutoff = now - 3.0
        while self.rate_window and self.rate_window[0] < cutoff:
            self.rate_window.pop(0)

        if self.flip:
            frame = cv2.flip(frame, -1)

        # A frozen camera keeps returning the SAME frame, and the topic keeps its
        # rate — so every rate check passes while the picture is an hour old.
        # Nothing in the driver raises an error. Hashing a stride of the buffer
        # is cheap and catches it.
        digest = hash(frame[::16, ::16].tobytes())
        if digest == self.last_digest:
            self.identical_frames += 1
        else:
            self.identical_frames = 0
        self.last_digest = digest

        stamp = self.get_clock().now().to_msg()

        # ── Published only while something is subscribed ─────────────────────
        #
        # Every publisher below is created unconditionally in __init__ — that is
        # what puts the topic in the graph, and a topic that appears only after
        # someone subscribes cannot be subscribed to. What is skipped here is
        # the WORK: building the message and handing it to DDS.
        #
        # image_raw is the expensive one. 640x480x3 is 921 kB per frame, and
        # serialising that at 15 Hz is 13 MB/s per camera whether or not
        # anything reads it. On this vehicle the segmentation engine subscribes
        # to one camera's raw topic and nothing subscribes to the other's, so
        # the second camera was paying full price to publish into a void.
        #
        # Measured, two USB cameras at 640x480: each capture_node sat at 100% of
        # a core, and the frame rate came out at 15 Hz against a requested 30 —
        # the node was the bottleneck, not the camera. The JPEG encode is a
        # small part of that; the raw publish is most of it.
        if self.pub_image.get_subscription_count() > 0:
            self.pub_image.publish(self.to_image_msg(frame, stamp))

        if self.pub_compressed is not None and \
                self.pub_compressed.get_subscription_count() > 0:
            ok, buf = cv2.imencode(
                ".jpg", frame,
                [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
            if ok:
                cm = CompressedImage()
                cm.header.stamp = stamp
                cm.header.frame_id = self.frame_id
                cm.format = "jpeg"
                cm.data = buf.tobytes()
                self.pub_compressed.publish(cm)
        # camera_info is small, but it is pointless without the image it
        # describes, and its subscriber is normally the same node.
        if self.pub_info.get_subscription_count() > 0:
            self.pub_info.publish(self.to_info_msg(stamp))
        # Counted whether or not anything was published: this is "frames read
        # from the camera", which is what the diagnostic is for. Counting
        # published messages instead would report a dead camera whenever the
        # operator is looking at a different one.
        self.frames_published += 1

    def to_image_msg(self, frame: np.ndarray, stamp) -> Image:
        h, w = frame.shape[:2]
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.height = h
        msg.width = w
        msg.encoding = "bgr8"          # OpenCV's native order; NOT rgb8
        msg.is_bigendian = 0
        msg.step = w * 3
        # ascontiguousarray because a flip or a crop can leave a non-contiguous
        # view, and tobytes() on one silently produces a differently-ordered
        # buffer — an image that looks like static.
        msg.data = np.ascontiguousarray(frame).tobytes()
        return msg

    def to_info_msg(self, stamp) -> CameraInfo:
        # Without a calibration: geometry only, K all zero. An UNCALIBRATED
        # CameraInfo is honest; a made-up intrinsic matrix is worse than none,
        # because anything that projects through it gets a confidently wrong
        # answer. Calibrate: ./scripts/run/module/camera.sh --calibrate
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self.frame_id
        info.width = self.width
        info.height = self.height
        info.distortion_model = "plumb_bob"
        c = self.calibration
        if c is not None:
            # Scaled to the frames actually streamed. A different ASPECT is a
            # cropped sensor mode, which no scale fixes: say so, publish none.
            kx, ky = self.width / c["width"], self.height / c["height"]
            if abs(kx - ky) > 0.01 * kx:
                self.get_logger().warn(
                    f"calibrated at {c['width']}x{c['height']}, streaming {self.width}x{self.height}: "
                    "a different aspect ratio is a cropped mode — recalibrate in this one",
                    throttle_duration_sec=60.0)
                return info
            k = c["K"]
            info.k = [k[0] * kx, 0.0, k[2] * kx, 0.0, k[4] * ky, k[5] * ky, 0.0, 0.0, 1.0]
            info.d = [float(v) for v in c["D"]]
            info.distortion_model = c["model"]
            info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            info.p = [info.k[0], 0.0, info.k[2], 0.0, 0.0, info.k[4], info.k[5], 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    # ── Health ─────────────────────────────────────────────────────────────

    def hz(self) -> float:
        if len(self.rate_window) < 2:
            return 0.0
        span = self.rate_window[-1] - self.rate_window[0]
        return (len(self.rate_window) - 1) / span if span > 0 else 0.0

    def publish_diagnostics(self) -> None:
        status = DiagnosticStatus()
        status.name = f"camera: {self.name}"
        status.hardware_id = self.device_str

        hz = self.hz()
        if self.cap is None:
            status.level = DiagnosticStatus.ERROR
            status.message = f"cannot open '{self.device_str}'"
        elif self.identical_frames >= self.frozen_after:
            # The failure a rate check cannot see.
            status.level = DiagnosticStatus.ERROR
            status.message = (
                f"FROZEN: {self.identical_frames} identical frames — "
                f"the topic is alive and the picture is not"
            )
        elif hz < self.fps * 0.5:
            status.level = DiagnosticStatus.WARN
            status.message = f"{hz:.1f} Hz, expected about {self.fps:.0f}"
        else:
            status.level = DiagnosticStatus.OK
            status.message = f"{hz:.1f} Hz at {self.width}x{self.height}"

        status.values = [
            KeyValue(key="device", value=self.device_str),
            KeyValue(key="resolution", value=f"{self.width}x{self.height}"),
            KeyValue(key="rate_hz", value=f"{hz:.2f}"),
            KeyValue(key="frames_published", value=str(self.frames_published)),
            KeyValue(key="identical_frames", value=str(self.identical_frames)),
            KeyValue(key="failed_reads", value=str(self.consecutive_failures)),
        ]

        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [status]
        self.pub_diag.publish(arr)

    def destroy_node(self) -> bool:
        if self.cap is not None:
            self.cap.release()
        return super().destroy_node()


def main() -> None:
    # Before rclpy, so `--list` works with no ROS graph and no arguments to strip.
    if "--list" in sys.argv:
        sys.exit(list_devices())

    rclpy.init()
    node = CaptureNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
