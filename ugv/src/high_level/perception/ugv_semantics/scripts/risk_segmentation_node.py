#!/usr/bin/env python3
"""The fast semantic loop: SAM 3.1 turns the VLM's labels into a risk image.

    ros2 launch ugv_semantics semantics.launch.py

    in   /ugv/cam/front/image_raw            sensor_msgs/Image
         /ugv/cam/front/camera_info          sensor_msgs/CameraInfo (optional)
         /ugv/semantics/terrain              ugv_msgs/TerrainAssessment
         /livox/lidar                        sensor_msgs/PointCloud2: each label's height (overhead.py)
    out  /ugv/semantics/risk                 sensor_msgs/Image 32FC1, 0..1 per pixel
         /ugv/semantics/risk/camera_info     intrinsics AT THE RISK IMAGE'S SIZE
         /ugv/semantics/preferred            sensor_msgs/Image mono8, 255 = preferred surface
         /ugv/semantics/overlay              sensor_msgs/Image rgb8, for looking at
         /ugv/semantics/overlay/compressed   JPEG of the same, for the tablet over the satellite link
                                             (encoded only while someone subscribes)
         /ugv/semantics/regions              std_msgs/String JSON: the labels as used, with their heights

Before the first VLM answer — and with use_vlm:=false, which is phase 3 of the
plan — it segments a FIXED label set from the config, so the map gets water,
mud and logs from the very first frame instead of waiting for the slow loop.

The risk image keeps the camera frame's stamp and frame. The terrain map
projects it with the camera pose AT THAT STAMP, so a 100 ms segmentation is
placed where the camera was, not where it is now.
"""

from __future__ import annotations

import json
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy, qos_profile_sensor_data)
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from ugv_msgs.msg import TerrainAssessment

from ugv_semantics.image_utils import (compressed_msg_to_rgb, float_to_image_msg, image_msg_to_rgb,
                                       mono_to_image_msg, resize_rgb, rgb_to_image_msg,
                                       rgb_to_jpeg_msg)
from ugv_semantics.overhead import is_overhead, judge, label_heights, min_elevation_deg, project
from ugv_semantics.risk_image import annotate, compose_risk, label_view, overlay, pick_prompts
from ugv_semantics.terrain_schema import Region, normalize_label


class RiskSegmentationNode(Node):
    def __init__(self) -> None:
        super().__init__("risk_segmentation_node")
        p = self.declare_parameter
        image_topic = p("image_topic", "/ugv/cam/front/image_raw").value
        # Empty = the image topic's sibling (.../image_raw -> .../camera_info), so
        # pointing the node at another camera cannot leave the intrinsics behind.
        base = image_topic[:-len("/compressed")] if image_topic.endswith("/compressed") else image_topic
        info_topic = p("camera_info_topic", "").value or base.rsplit("/", 1)[0] + "/camera_info"
        terrain_topic = p("terrain_topic", "/ugv/semantics/terrain").value
        self.width = p("process_width", 640).value
        self.period = 1.0 / max(0.1, p("max_rate_hz", 10.0).value)
        self.prior = p("unlabelled_risk", 0.5).value
        # At most this many labels per frame (0 = all): SAM's time grows ~80 ms per label (pick_prompts).
        self.max_prompts = int(p("max_prompts", 5).value)
        self.use_vlm = p("use_vlm", True).value
        self.publish_overlay = p("publish_overlay", True).value
        self.frame_override = p("camera_frame", "").value
        self.hfov_deg = p("fallback_hfov_deg", 78.0).value
        # Overhead things by their height (overhead.py): the LiDAR's points in each label's mask, heights in
        # ground_frame; all above clearance_m (the terrain map's canopy clearance) = overhead, drive under it.
        self.ground_frame = p("ground_frame", "base_footprint").value
        self.clearance = float(p("overhead_clearance_m", 2.4).value)
        self.min_points = int(p("overhead_min_points", 20).value)
        self.scan_age = float(p("max_scan_age_s", 1.0).value)
        self.convention = p("camera_convention", "auto").value    # the URDF's camera frame is x-ahead
        self.min_elev = float(p("overhead_min_elevation_deg", 3.0).value)   # "above the camera": by this much
        labels = p("fixed_labels", ["standing water", "mud", "tall grass", "fallen log",
                                    "rock", "tree trunk", "dirt trail", "gravel road"]).value
        risks = p("fixed_risks", [0.9, 0.8, 0.6, 1.0, 0.8, 1.0, 0.1, 0.05]).value
        preferred = p("fixed_preferred", [False, False, False, False, False, False, True, True]).value
        if not (len(labels) == len(risks) == len(preferred)):
            raise ValueError("fixed_labels, fixed_risks and fixed_preferred differ in length")
        self.fixed = [Region(normalize_label(l), float(r), bool(pf))
                      for l, r, pf in zip(labels, risks, preferred)]

        # segmenter: san (ROAM's: every pixel one of the VLM's labels or "other"; 2026-12-14 it found the ground
        # where SAM 3 often found none) or sam3 (SAM 3.1: the instances each phrase matches). SAN that does not
        # load (its packages under san_pythonpath missing) falls back to SAM 3.1, said in the log.
        self.segmenter = p("segmenter", "san").value
        self.seg = None
        if self.segmenter == "san":
            try:
                from ugv_semantics.san_segmenter import DEFAULT_CONFIG, DEFAULT_PYTHONPATH, SanSegmenter
                self.seg = SanSegmenter(pythonpath=p("san_pythonpath", DEFAULT_PYTHONPATH).value,
                                        config=p("san_config", DEFAULT_CONFIG).value,
                                        weights=p("san_weights", "").value,
                                        device=p("device", "cuda").value,
                                        log=lambda s: self.get_logger().info(s))
                self.max_prompts = 0           # one pass for any number of labels: all of them
            except Exception as exc:          # noqa: BLE001 - any import / load failure: SAM 3.1 instead
                self.get_logger().error(f"SAN did not load ({exc!r}): SAM 3.1 instead")
                self.segmenter = "sam3"
        if self.seg is None:
            from ugv_semantics.sam3_segmenter import Sam3Segmenter
            self.seg = Sam3Segmenter(version=p("sam3_version", "sam3.1").value,
                                     checkpoint=p("checkpoint", "").value,
                                     device=p("device", "cuda").value,
                                     confidence=p("confidence", 0.4).value,
                                     dtype=p("dtype", "bfloat16").value,
                                     compile=p("compile", False).value,
                                     log=lambda s: self.get_logger().info(s))

        self.pub_risk = self.create_publisher(Image, "/ugv/semantics/risk", 2)
        self.pub_info = self.create_publisher(CameraInfo, "/ugv/semantics/risk/camera_info", 2)
        self.pub_pref = self.create_publisher(Image, "/ugv/semantics/preferred", 2)
        self.pub_overlay = self.create_publisher(Image, "/ugv/semantics/overlay", 2)
        self.pub_overlay_jpeg = self.create_publisher(CompressedImage, "/ugv/semantics/overlay/compressed", 2)
        # every label SAN gave, in its own colour with its name (SAM 3.1 has no such map: not published)
        self.pub_labels_jpeg = self.create_publisher(CompressedImage, "/ugv/semantics/labels/compressed", 2)
        self.pub_regions = self.create_publisher(String, "/ugv/semantics/regions", 2)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self._scan = None                 # (PointCloud2, monotonic time)
        self.create_subscription(PointCloud2, p("lidar_topic", "/livox/lidar").value, self._on_scan,
                                 qos_profile_sensor_data)
        # .../compressed: JPEG from the camera node — ~30x less to move than a raw
        # 2064x1552 frame (9.6 MB), and decoded straight to process_width.
        msg_type = CompressedImage if image_topic.endswith("/compressed") else Image
        self.create_subscription(msg_type, image_topic, self._on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, info_topic, self._on_info, qos_profile_sensor_data)
        latched = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TerrainAssessment, terrain_topic, self._on_terrain, latched)

        self._lock = threading.Lock()
        self._frame = None
        self._ready = threading.Event()
        self._info: CameraInfo | None = None
        self._regions = list(self.fixed)
        self._regions_src = "fixed labels"
        self._running = True
        self._worker = threading.Thread(target=self._loop, name="sam3_worker", daemon=True)
        self._worker.start()
        self.get_logger().info(f"{self.seg.version} on {image_topic}; labels from "
                               f"{'the VLM, fixed set until it answers' if self.use_vlm else 'the fixed set'}")

    # ── inputs ──────────────────────────────────────────────────────────────

    def _on_image(self, msg) -> None:
        with self._lock:
            self._frame = msg
        self._ready.set()

    def _on_info(self, msg: CameraInfo) -> None:
        self._info = msg

    def _on_scan(self, msg: PointCloud2) -> None:
        self._scan = (msg, time.monotonic())

    def _on_terrain(self, msg: TerrainAssessment) -> None:
        if not self.use_vlm or not msg.regions:
            return
        regions = [Region(normalize_label(r.label), float(r.risk), bool(r.preferred))
                   for r in msg.regions if normalize_label(r.label)]
        with self._lock:
            self._regions = regions
            self._regions_src = f"VLM{' (stale)' if msg.stale else ''}"

    # ── processing ──────────────────────────────────────────────────────────

    def _loop(self) -> None:
        next_t = 0.0
        while self._running and rclpy.ok():
            if not self._ready.wait(timeout=0.5):
                continue
            wait = next_t - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            next_t = time.monotonic() + self.period
            with self._lock:
                msg, regions = self._frame, pick_prompts(self._regions, self.max_prompts, self.prior)
                self._ready.clear()
            try:
                self._process(msg, regions)
            except Exception as exc:
                self.get_logger().error(f"segmentation failed: {exc}", throttle_duration_sec=5.0)

    def _process(self, msg: Image, regions) -> None:
        if isinstance(msg, CompressedImage):
            rgb = compressed_msg_to_rgb(msg, self.width)
        else:
            rgb = resize_rgb(image_msg_to_rgb(msg), self.width)
        res = self.seg.segment(rgb, [r.label for r in regions])
        header = msg.header
        if self.frame_override:
            header.frame_id = self.frame_override
        # Each label by its height: overhead ones (a roof above the vehicle) paint no ground; low ones are 1.0.
        info = self._scaled_info(header, rgb.shape)
        heights, cam = self._heights(res.masks, header.frame_id, info, rgb.shape[:2])
        judged = [judge(r, heights.get(r.label), self.clearance, self.min_points,
                        above_m=self._above(r.label, res.masks, info, cam)) for r in regions]
        used = [j.region for j in judged if j.region is not None]
        notes = {r.label: j.note for r, j in zip(regions, judged) if j.note}
        risk, preferred, owner = compose_risk(rgb.shape[:2], res.masks, used, self.prior)
        legend = None
        if getattr(res, "label_map", None) is not None:
            lview, legend = label_view(rgb, res.label_map, res.vocab)
            if self.pub_labels_jpeg.get_subscription_count() > 0:
                self.pub_labels_jpeg.publish(rgb_to_jpeg_msg(lview, header))
        self.pub_regions.publish(String(data=json.dumps({"t": time.time(), "labels": legend, "regions": [
            {"label": r.label, "risk": None if j.region is None else round(float(j.region.risk), 2),
             "preferred": bool(j.region is not None and j.region.preferred), "note": j.note,
             "height_m": (round(heights[r.label].low, 2) if r.label in heights else None)}
            for r, j in zip(regions, judged)]})))
        self.pub_risk.publish(float_to_image_msg(risk, header))
        self.pub_pref.publish(mono_to_image_msg(preferred, header))
        self.pub_info.publish(info)
        if self.publish_overlay:
            view = annotate(overlay(rgb, risk, owner), res.masks, regions, notes)
            self.pub_overlay.publish(rgb_to_image_msg(view, header))
            # The JPEG only for a subscriber (the tablet): an encode nobody
            # reads is CPU taken from the vehicle for nothing.
            if self.pub_overlay_jpeg.get_subscription_count() > 0:
                self.pub_overlay_jpeg.publish(rgb_to_jpeg_msg(view, header))

        found = ", ".join(f"{k}:{res.instances[k]}" for k in res.masks if res.instances[k])
        self.get_logger().info(
            f"{self._regions_src}: backbone {res.backbone_ms:.0f} ms + {len(regions)} prompts "
            f"{res.prompts_ms:.0f} ms; found {found or 'nothing'}", throttle_duration_sec=5.0)

    def _camera(self, camera_frame: str):
        """(R ground <- optical, the camera's height) from TF, or None."""
        try:
            t_axes = self.tf.lookup_transform(self.ground_frame, camera_frame, Time())
        except TransformException:
            return None
        Ra, ta = _matrix(t_axes)
        body = self.convention == "body" or (self.convention == "auto" and Ra[0, 0] > Ra[0, 2])
        R = Ra @ np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]]) if body else Ra
        return R, float(ta[2]), body

    def _above(self, label, masks, info: CameraInfo, cam):
        """The camera's height when all of an overhead label's mask is above the horizon, else None."""
        m = masks.get(label)
        if cam is None or m is None or not m.any() or not is_overhead(label):
            return None
        k = info.k
        elev = min_elevation_deg(m, k[0], k[4], k[2], k[5], cam[0])
        return cam[1] if elev is not None and elev > self.min_elev else None

    def _heights(self, masks, camera_frame: str, info: CameraInfo, shape):
        """Each mask's LiDAR heights (overhead.label_heights) from the latest scan, and the camera's pose
        (_camera); ({}, ...) without a scan."""
        cam = self._camera(camera_frame) if camera_frame else None
        scan = self._scan
        if cam is None or scan is None or time.monotonic() - scan[1] > self.scan_age:
            return {}, cam
        cloud = scan[0]
        try:
            t_cam = self.tf.lookup_transform(camera_frame, cloud.header.frame_id, Time())
            t_gnd = self.tf.lookup_transform(self.ground_frame, cloud.header.frame_id, Time())
        except TransformException as exc:
            self.get_logger().warn(f"no transform for the LiDAR heights: {exc}", throttle_duration_sec=30.0)
            return {}, cam
        from sensor_msgs_py import point_cloud2
        pts = point_cloud2.read_points_numpy(cloud, field_names=("x", "y", "z"), skip_nans=True).astype(float)
        if not len(pts):
            return {}, cam
        Rc, tc = _matrix(t_cam)
        Rg, tg = _matrix(t_gnd)
        k = info.k
        uv, idx = project(pts @ Rc.T + tc, k[0], k[4], k[2], k[5], shape, cam[2])
        z = (pts[idx] @ Rg.T + tg)[:, 2]
        return label_heights(masks, uv, z), cam

    def _scaled_info(self, header, small_shape) -> CameraInfo:
        """Intrinsics for the RISK image, which is smaller than the camera's."""
        sh, sw = small_shape[:2]
        out = CameraInfo()
        out.header = header
        out.width, out.height = sw, sh
        info = self._info
        if info is not None and info.k[0] > 0 and info.width:
            # camera_info may be for a different capture size than the frames
            # (the calibration file says 1920x1200 whatever the driver streams);
            # scale from ITS size, not the frame's.
            kx, ky = sw / info.width, sh / info.height
            k = list(info.k)
            out.k = [k[0] * kx, 0.0, k[2] * kx, 0.0, k[4] * ky, k[5] * ky, 0.0, 0.0, 1.0]
            out.d = list(info.d)
            out.distortion_model = info.distortion_model
        else:
            # No calibration published: a pinhole from the horizontal FOV. Good
            # enough to see the pipeline work; wrong by metres at range until
            # the camera is calibrated (see ugv_camera/config/calibration).
            f = (sw / 2.0) / math.tan(math.radians(self.hfov_deg) / 2.0)
            out.k = [f, 0.0, sw / 2.0, 0.0, f, sh / 2.0, 0.0, 0.0, 1.0]
            out.distortion_model = "plumb_bob"
            out.d = [0.0] * 5
        out.p = [out.k[0], 0.0, out.k[2], 0.0, 0.0, out.k[4], out.k[5], 0.0, 0.0, 0.0, 1.0, 0.0]
        out.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        return out

    def destroy_node(self) -> None:
        self._running = False
        self._ready.set()
        self._worker.join(timeout=2.0)
        super().destroy_node()


def _matrix(t):
    q, tr = t.transform.rotation, t.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return R, np.array([tr.x, tr.y, tr.z])


def main() -> None:
    rclpy.init()
    node = RiskSegmentationNode()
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
