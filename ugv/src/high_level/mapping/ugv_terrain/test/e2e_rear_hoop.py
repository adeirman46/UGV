#!/usr/bin/env python3
"""The terrain map node (elevation_mapping_cupy inside) end to end, fed what
the rear-hoop sensors would send.

    ./scripts/ugv.sh python3 /workspace/ugv/src/high_level/mapping/ugv_terrain/test/e2e_rear_hoop.py

No hardware. It publishes, from the URDF: FAST-LIO2's TF bridge (with the
upside-down roll), a scan ray-cast from the MID-360 on the rear hoop (the
ground, a 0.4 m rock, the vehicle's own deck) in FAST-LIO2's `body` frame after
its blind, and a risk image (left half 0.9, right half 0.1) with camera_info.
Then it reads /ugv/terrain/costmap and checks: the rock is lethal, the camera's
risk lands on the right sides, the ground behind the deck stays unknown, and the
vehicle does not map itself (its footprint starts as the ground it stands on).
Run it again after measuring the mount: it reads the URDF.

Not a pytest (it starts a ROS node and takes ~20 s); exit status 0 = pass.
"""
import math, os, subprocess, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_HERE, ".."))
sys.path.insert(0, _HERE)
from ugv_terrain.urdf_geometry import VehicleGeometry, quaternion, inverse
from test_emc_map import _raycast

g = VehicleGeometry.from_xacro()
T_bl, T_bi = g.T("livox_frame"), g.T("livox_imu")
o = T_bl[:3, 3]; gz = g.ground_z()
az, el = np.meshgrid(np.radians(np.arange(0, 360, 0.5)), np.radians(np.arange(-52, 7, 0.25)), indexing="ij")
dirs = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], -1).reshape(-1, 3)
rock = (np.array([5.0, 1.5, gz]), np.array([5.6, 2.1, gz + 0.4]))
t = _raycast(o, dirs, [(b.corners().min(0), b.corners().max(0)) for b in g.boxes] + [rock], gz)
pts_base = o + dirs[np.isfinite(t)] * t[np.isfinite(t)][:, None]
pts_imu = (pts_base - T_bi[:3, 3]) @ T_bi[:3, :3]            # FAST-LIO2's body frame (the IMU)
pts_lidar = (pts_base - T_bl[:3, 3]) @ T_bl[:3, :3]
pts_imu = pts_imu[np.linalg.norm(pts_lidar, axis=1) > 2.45].astype(np.float32)   # its blind

def tf(parent, child, T):
    m = TransformStamped(); m.header.frame_id = parent; m.child_frame_id = child
    m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = (float(v) for v in T[:3, 3])
    q = quaternion(T[:3, :3])
    m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w = q
    return m

# A real MID-360 frame is ~20 000 points. The full ray-cast (~100 000, 1.2 MB a
# message) is mostly DROPPED by DDS over loopback here — the same large-message
# loss that made raw camera frames arrive at under 1 Hz — so send scan-sized
# slices, as the sensor does, cycling through the whole set.
rng = np.random.default_rng(0)
pts_imu = pts_imu[rng.permutation(len(pts_imu))]
slices = np.array_split(pts_imu, max(1, len(pts_imu) // 20000))
print(f"scan: {len(pts_imu)} points in {len(slices)} frames of ~{len(slices[0])}", flush=True)
LOG_PATH = "/tmp/ugv_terrain_e2e.log"
LOG = open(LOG_PATH, "w")
proc = subprocess.Popen(["python3", "/workspace/ugv/install/ugv_terrain/lib/ugv_terrain/terrain_map_node.py",
                         "--ros-args", "--params-file",
                         "/workspace/ugv/install/ugv_terrain/share/ugv_terrain/config/terrain.yaml"],
                        stdout=LOG, stderr=subprocess.STDOUT, text=True)
print("node started", flush=True)
rclpy.init()
n = Node("e2e_feeder")
(a_xyz, a_q), (b_xyz, b_q) = g.lio_bridge()
def Tq(xyz, q):
    x, y, z, w = q
    R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                  [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = xyz; return T
stb = StaticTransformBroadcaster(n)
stb.sendTransform([tf("odom", "camera_init", Tq(a_xyz, a_q)), tf("camera_init", "body", np.eye(4)),
                   tf("body", "base_link", Tq(b_xyz, b_q)),
                   tf("base_link", "front_camera_optical_frame", g.T("front_camera_optical_frame"))])
pub_cloud = n.create_publisher(PointCloud2, "/cloud_registered_body", 5)
pub_risk = n.create_publisher(Image, "/ugv/semantics/risk", 2)
pub_info = n.create_publisher(CameraInfo, "/ugv/semantics/risk/camera_info", 2)
grid = {}
n.create_subscription(OccupancyGrid, "/ugv/terrain/costmap", lambda m: grid.update(m=m), 2)
W, H = 640, 480
risk = np.full((H, W), 0.1, np.float32); risk[:, :W // 2] = 0.9      # left of the image = +y
t0 = time.monotonic(); k = 0
while time.monotonic() - t0 < 20.0:
    rclpy.spin_once(n, timeout_sec=0.05)
    if time.monotonic() - t0 > 4.0 and k % 2 == 0:          # ~10 Hz, like the sensor
        h = Header(frame_id="body", stamp=n.get_clock().now().to_msg())
        pub_cloud.publish(point_cloud2.create_cloud_xyz32(h, slices[(k // 2) % len(slices)]))
        hi = Header(frame_id="front_camera_optical_frame", stamp=h.stamp)
        info = CameraInfo(header=hi, width=W, height=H, distortion_model="plumb_bob")
        info.k = [260.0, 0.0, W / 2, 0.0, 260.0, H / 2, 0.0, 0.0, 1.0]; info.d = [0.0] * 5
        pub_info.publish(info)
        img = Image(header=hi, width=W, height=H, encoding="32FC1", step=W * 4, data=risk.tobytes())
        pub_risk.publish(img)
    k += 1
import signal
print("feeding done; costmap received:", "m" in grid, flush=True)
proc.send_signal(signal.SIGINT)
try:
    proc.wait(timeout=10)
except subprocess.TimeoutExpired:
    proc.kill()
log = open(LOG_PATH).read()
print("\n".join(l for l in log.splitlines() if "from the URDF" in l or "elevation_mapping_cupy" in l or "Error" in l or "Traceback" in l or "scans" in l)[:2500])
m = grid.get("m")
assert m is not None, "no costmap arrived"
res, ox, oy, w = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y, m.info.width
d = np.array(m.data, np.int16).reshape(m.info.height, w)          # [iy, ix]
def at(x, y): return int(d[int(math.floor((y - oy) / res)), int(math.floor((x - ox) / res))])
def area(x0, x1, y0, y1):
    return d[int((y0 - oy) / res):int((y1 - oy) / res) + 1, int((x0 - ox) / res):int((x1 - ox) / res) + 1]
rock, left, right = area(4.95, 5.65, 1.45, 2.15).max(), at(6.5, 3.0), at(6.5, -3.0)
ahead, itself = at(1.6, 0.0), area(-1.2, 1.2, -0.7, 0.7).max()
print(f"costmap {w}x{m.info.height} @ {res:.2f} m in {m.header.frame_id}")
checks = [
    (f"rock: max cost {rock} (lethal = 100)", rock == 100),
    (f"open ground left (+y): {left} (camera 0.9)", 80 <= left <= 95),
    (f"open ground right (-y): {right} (camera 0.1)", 5 <= right <= 20),
    (f"just ahead of the deck: {ahead} (hidden from both sensors: -1)", ahead == -1),
    (f"the vehicle itself: max {itself} (its own ground, not an obstacle: < 10)", itself < 10),
]
# The first 5 s window carries the one-off start: CuPy loading its kernels,
# torch its traversability filter. The last window is the steady state.
ms = [float(x) for x in __import__("re").findall(r"([0-9.]+) ms each", log)]
if len(ms) >= 2:
    checks.append((f"map update: {ms[-1]:.1f} ms per scan, steady (first window {ms[0]:.0f} ms: "
                   f"kernels loading; plan: 10-20 Hz)", ms[-1] < 50.0))
for text, ok in checks:
    print(f"  {'PASS' if ok else 'FAIL'}  {text}")
sys.exit(0 if all(ok for _, ok in checks) else 1)
