"""The sensor mount, as the URDF describes it and as everything else reads it.

    python3 -m pytest ugv/src/high_level/mapping/ugv_terrain/test -q      (in the container: needs xacro)

The cluster on the rear hoop, from the top: the IMX900 3 cm above the MID-360,
the MID-360 upside down, the CCTV camera 15 cm below it. These check that the
URDF says exactly that, and that the transforms built from it — the FAST-LIO2
bridge above all — come out right with a 180-degree roll in them.
"""

import math
import os
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ugv_terrain.urdf_geometry import (VehicleGeometry, inverse, quaternion,  # noqa: E402
                                       rpy_matrix, transform)

_LIO = os.path.join(os.path.dirname(__file__), "..", "..", "..", "localization", "ugv_localization",
                    "config")


@pytest.fixture(scope="module")
def g():
    try:
        return VehicleGeometry.from_xacro()
    except Exception as exc:                                          # pragma: no cover
        pytest.skip(f"no xacro here: {exc}")


def _quat_to_matrix(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def test_the_lidar_is_upside_down(g):
    R = g.T("livox_frame")[:3, :3]
    assert np.allclose(R, np.diag([1.0, -1.0, -1.0]), atol=1e-9)    # roll 180: x still forward
    assert g.lidar_fov() == (-52.0, 7.0)


def test_the_cluster_is_stacked_as_given(g):
    lidar = g.T("livox_frame")[:3, 3]
    cam = g.T("front_camera_optical_frame")[:3, 3]
    cctv = g.T("cctv_camera_link")[:3, 3]
    assert math.isclose(cam[2] - lidar[2], 0.03, abs_tol=1e-9)       # camera 3 cm above
    assert math.isclose(lidar[2] - cctv[2], 0.15, abs_tol=1e-9)      # LiDAR 15 cm above the CCTV
    assert abs(lidar[1]) < 1e-9 and abs(cam[1]) < 1e-9               # on the centreline
    lo, hi = g.self_box()
    for p in (lidar, cam, cctv):                                     # under the hoop's top frame
        assert (p >= lo).all() and (p <= hi).all()


def test_the_camera_looks_forward_and_down(g):
    R = g.T("front_camera_optical_frame")[:3, :3]
    forward = R[:, 0]
    assert forward[0] > 0.8 and forward[2] < 0                       # x-forward, pitched down


def test_the_imu_offset_is_the_datasheet_extrinsic(g):
    """livox_imu must be where FAST-LIO2 thinks the IMU is: the inverse of its
    extrinsic_T (the LiDAR seen from the IMU), in BOTH configs."""
    imu_in_lidar = (inverse(g.T("livox_frame")) @ g.T("livox_imu"))[:3, 3]
    for name in ("fastlio_mid360.yaml", "fastlio_sim.yaml"):
        p = yaml.safe_load(open(os.path.join(_LIO, name)))["/**"]["ros__parameters"]["mapping"]
        assert np.allclose(imu_in_lidar, -np.array(p["extrinsic_T"]), atol=1e-6), name


def test_quaternion_round_trips_every_rotation():
    rng = np.random.default_rng(0)
    cases = [(math.pi, 0, 0), (0, math.pi, 0), (0, 0, math.pi), (math.pi, 0.3, -1.0)]
    cases += [tuple(rng.uniform(-math.pi, math.pi, 3)) for _ in range(50)]
    for rpy in cases:
        R = rpy_matrix(*rpy)
        assert np.allclose(_quat_to_matrix(quaternion(R)), R, atol=1e-9), rpy


def test_the_lio_bridge_puts_base_link_where_the_vehicle_is(g):
    """odom -> camera_init -> body -> base_link must give the vehicle's true pose
    for ANY motion, with the sensor upside down."""
    (a_xyz, a_q), (b_xyz, b_q) = g.lio_bridge()
    T_odom_ci = np.eye(4); T_odom_ci[:3, :3] = _quat_to_matrix(a_q); T_odom_ci[:3, 3] = a_xyz
    T_body_base = np.eye(4); T_body_base[:3, :3] = _quat_to_matrix(b_q); T_body_base[:3, 3] = b_xyz
    T_base_imu = g.T("livox_imu")
    start = transform((0.0, 0.0, -g.ground_z()))                     # base_link at rest, in odom
    assert np.allclose(T_odom_ci @ np.eye(4) @ T_body_base, start, atol=1e-9)
    for motion in (transform((3.0, -1.0, 0.2), (0.05, -0.1, 0.8)), transform((-2.0, 4.0, 0.0), (0, 0, 3.0))):
        truth = motion @ start                                       # where base_link really is
        T_ci_body = inverse(T_odom_ci) @ truth @ T_base_imu          # what FAST-LIO2 reports
        assert np.allclose(T_odom_ci @ T_ci_body @ T_body_base, truth, atol=1e-9)


def test_the_hull_box_reaches_from_the_ground_to_the_deck(g):
    lo, hi = g.hull_box()
    assert math.isclose(lo[2], g.ground_z(), abs_tol=1e-9)
    assert math.isclose(hi[2] - g.ground_z(), 1.119, abs_tol=1e-3)   # the deck, 1.119 m measured


def test_blind_covers_the_vehicle_and_not_the_ground(g):
    blind = g.lidar_blind(margin=0.0)
    o = g.T("livox_frame")[:3, 3]
    lo, hi = g.hull_box()
    deck = np.array([[x, y, hi[2]] for x in (lo[0], hi[0]) for y in (lo[1], hi[1])])
    assert blind >= np.linalg.norm(deck - o, axis=1).max() - 1e-9
    assert g.lidar_blind() < g.lidar_nearest_ground(), "the blind would cost the nearest ground"


def test_the_deck_hides_the_near_ground_from_the_camera(g):
    ahead = g.camera_ground_from()
    assert 0.5 < ahead < 6.0                     # some, not all: the camera is above the deck
