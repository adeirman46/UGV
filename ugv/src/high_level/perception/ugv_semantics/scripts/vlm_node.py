#!/usr/bin/env python3
"""The slow semantic loop: what is in front of the vehicle, and how risky is it.

    ros2 launch ugv_semantics semantics.launch.py

    in   /ugv/cam/front/image_raw         sensor_msgs/Image (or .../compressed)
    out  /ugv/semantics/terrain           ugv_msgs/TerrainAssessment (latched)

Asks the VLM (Cosmos-Reason2 behind vLLM, by default) for a terrain table on
SCENE CHANGE, not every frame — see ugv_semantics/novelty.py. One request in
flight at a time, on its own thread, always with the NEWEST frame: a queue of
frames would only make answers older.

The safety rules from the plan, in this node:
  * an answer that does not parse is dropped; the last good table stays;
  * a table older than stale_after_s is re-published with stale=True, which is
    the planner's cue to slow down;
  * nothing here can stop the vehicle. A dead VLM server means stale tables, not
    a dead node.
"""

from __future__ import annotations

import json
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy, qos_profile_sensor_data)
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from ugv_msgs.msg import TerrainAssessment, TerrainRegion

from ugv_semantics.image_utils import compressed_msg_to_rgb, image_msg_to_rgb, resize_rgb
from ugv_semantics.novelty import NoveltyGate
from ugv_semantics.terrain_schema import DEFAULT_VEHICLE, Assessment, LabelMemory
from ugv_semantics.vlm_client import make_client


class VlmNode(Node):
    def __init__(self) -> None:
        super().__init__("vlm_node")
        p = self.declare_parameter
        image_topic = p("image_topic", "/ugv/cam/front/image_raw").value
        out_topic = p("output_topic", "/ugv/semantics/terrain").value
        backend = p("backend", "openai").value
        # mission_context, not context: rclpy's Node already has a read-only
        # `context` property, and assigning to it kills the node at startup.
        self.mission_context = p("mission_context", "").value
        self.stale_after = p("stale_after_s", 20.0).value
        # Each label's risk averaged over the last label_memory answers (ROAM): one odd answer cannot flip it.
        self.memory = LabelMemory(p("label_memory", 3).value)
        self.image_width = p("image_width", 640).value
        self.gate = NoveltyGate(threshold=p("novelty_threshold", 0.12).value,
                                min_period_s=p("min_period_s", 1.0).value,
                                max_period_s=p("max_period_s", 15.0).value)
        # Declared ONCE and handed to both names: each backend calls it
        # differently, and declaring a parameter twice raises at startup.
        max_tokens = p("max_tokens", 400).value
        self.client = make_client(
            backend,
            base_url=p("base_url", "http://127.0.0.1:8000/v1").value,
            model=p("served_model", "ugv-vlm").value,
            model_id=p("hf_model", "nvidia/Cosmos-Reason2-8B").value,
            timeout_s=p("request_timeout_s", 30.0).value,
            max_tokens=max_tokens,
            max_new_tokens=max_tokens,
            image_max_side=self.image_width,
            vehicle=p("vehicle_description", DEFAULT_VEHICLE).value,
        )
        self.model_name = p("model_label", "cosmos-reason2-8b").value

        latched = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(TerrainAssessment, out_topic, latched)
        # Every exchange for the operator to read (ugv/tools/semantics/semantics_view.py): the prompts, the model's
        # answer, the table, or what went wrong.
        self.pub_debug = self.create_publisher(String, p("debug_topic", "/ugv/semantics/vlm_debug").value, latched)
        if image_topic.endswith("/compressed"):
            self.create_subscription(CompressedImage, image_topic, self._on_compressed,
                                     qos_profile_sensor_data)
        else:
            self.create_subscription(Image, image_topic, self._on_image, qos_profile_sensor_data)

        self._frame = None            # (rgb, header) — the newest only
        self._frame_lock = threading.Lock()
        self._frame_ready = threading.Event()
        self._last_good: TerrainAssessment | None = None
        self._last_good_t = 0.0
        self._answers = self._failures = 0

        self._running = True
        self._worker = threading.Thread(target=self._loop, name="vlm_worker", daemon=True)
        self._worker.start()
        self.create_timer(1.0, self._stale_check)
        self.get_logger().info(f"VLM ({backend}) on {image_topic} -> {out_topic}")

    # ── input ───────────────────────────────────────────────────────────────

    def _store(self, rgb, header) -> None:
        with self._frame_lock:
            self._frame = (resize_rgb(rgb, self.image_width), header)
        self._frame_ready.set()

    def _on_image(self, msg: Image) -> None:
        try:
            self._store(image_msg_to_rgb(msg), msg.header)
        except ValueError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=10.0)

    def _on_compressed(self, msg: CompressedImage) -> None:
        self._store(compressed_msg_to_rgb(msg), msg.header)

    # ── the loop ────────────────────────────────────────────────────────────

    def _loop(self) -> None:
        while self._running and rclpy.ok():
            if not self._frame_ready.wait(timeout=0.5):
                continue
            with self._frame_lock:
                frame = self._frame
                self._frame_ready.clear()
            if frame is None or not self._running:
                continue        # woken by destroy_node(), not by a frame
            rgb, header = frame
            now = time.monotonic()
            ask, reason, dist, emb = self.gate.check(rgb, now)
            if not ask:
                continue
            self.gate.mark(emb, now)
            result = self.client.assess(rgb, self.mission_context)
            used = self.memory.smooth(result.assessment) if result.ok else None
            self._publish_debug(result, reason, dist, used)
            if result.ok:
                self._answers += 1
                self._publish(used, header, result.latency_s)
                self.get_logger().info(
                    f"[{reason}, d={dist:.2f}] {result.latency_s:.1f}s  "
                    f"{used.scene!r}: " + ", ".join(
                        f"{r.label}={r.risk:.1f}{'*' if r.preferred else ''}" for r in used.regions))
            else:
                self._failures += 1
                self.get_logger().warn(f"VLM: {result.error} — keeping the last table",
                                       throttle_duration_sec=5.0)
                # Retry sooner than max_period, but not in a hot loop.
                self.gate.mark(emb, now - self.gate.max_period_s + 3.0)

    def _publish(self, a: Assessment, header, latency: float) -> None:
        m = TerrainAssessment()
        m.header = header
        m.scene, m.notes = a.scene, a.notes
        m.regions = [TerrainRegion(label=r.label, risk=float(r.risk), preferred=r.preferred)
                     for r in a.regions]
        m.model = self.model_name
        m.latency_s = float(latency)
        m.stale = False
        self._last_good, self._last_good_t = m, time.monotonic()
        self.pub.publish(m)

    def _publish_debug(self, result, reason: str, dist: float, used: Assessment | None = None) -> None:
        """The exchange for the operator: the answer as the model gave it, and the table as it is USED
        (solid things at 1.0, each label averaged with the last answers)."""
        answer = (result.raw or "").strip()
        a = used or result.assessment
        msg = {
            "t": time.time(), "ok": result.ok, "error": result.error, "latency_s": round(result.latency_s, 2),
            "why_asked": f"{reason}, d={dist:.2f}", "model": self.model_name,
            "system": getattr(self.client, "system", ""),
            "user": self.client.user_text(self.mission_context) if hasattr(self.client, "user_text") else "",
            "answer": answer,
            "scene": a.scene if a else "", "notes": a.notes if a else "",
            "regions": [{"label": r.label, "risk": round(float(r.risk), 2), "preferred": bool(r.preferred)}
                        for r in a.regions] if a else [],
        }
        self.pub_debug.publish(String(data=json.dumps(msg)))

    def _stale_check(self) -> None:
        if self._last_good is None:
            return
        age = time.monotonic() - self._last_good_t
        if age > self.stale_after and not self._last_good.stale:
            self._last_good.stale = True
            self.pub.publish(self._last_good)
            self.get_logger().warn(f"terrain table is {age:.0f}s old — published as stale")

    def destroy_node(self) -> None:
        self._running = False
        self._frame_ready.set()
        self._worker.join(timeout=2.0)
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = VlmNode()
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
