"""The mount check on scans with a known answer: an upside-down MID-360 whose
real height and tilt differ from the URDF's, and the deck below it, which the
check must not mistake for the ground.

    python3 -m pytest ugv/tools/calib -q          (in the container: needs xacro)
"""

import math
import os
import sys

import numpy as np
import pytest

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _HERE)
import lidar_mount as lm  # noqa: E402
from ugv_terrain.urdf_geometry import rpy_matrix  # noqa: E402


@pytest.fixture(scope="module")
def g():
    try:
        return lm.VehicleGeometry.from_xacro()
    except Exception as exc:                                          # pragma: no cover
        pytest.skip(f"no xacro here: {exc}")


def _scan(g, roll_deg, pitch_deg, height, seed=0):
    """Ground (and the deck) as a sensor with these TRUE trims and height sees them."""
    rng = np.random.default_rng(seed)
    R = rpy_matrix(math.radians(roll_deg), math.radians(pitch_deg), 0.0) @ rpy_matrix(math.pi, 0, 0)
    o = np.array([g.T("livox_frame")[0, 3], 0.0, height])          # ground frame: z = 0 on the ground
    r = rng.uniform(2.6, 14.0, 20000)
    a = rng.uniform(0, 2 * math.pi, 20000)
    ground = np.column_stack([o[0] + r * np.cos(a), r * np.sin(a), rng.normal(0, 0.01, 20000)])
    lo, hi = g.hull_box()
    gz = g.ground_z()
    deck = np.column_stack([rng.uniform(lo[0], hi[0], 4000), rng.uniform(lo[1], hi[1], 4000),
                            np.full(4000, hi[2] - gz)])
    pts = np.concatenate([ground, deck])
    return (pts - o) @ R                                            # R^T (p - o), row-wise


def test_the_urdf_mount_measures_as_itself(g):
    m = lm.measure_mount(_scan(g, 0.0, 0.0, g.height_above_ground("livox_frame")), g)
    assert abs(m["height"] - m["urdf_height"]) < 0.005
    assert abs(m["trim_roll_deg"]) < 0.1 and abs(m["trim_pitch_deg"]) < 0.1


def test_a_real_mount_is_measured_and_the_fix_printed(g):
    m = lm.measure_mount(_scan(g, 1.8, -1.2, 2.02, seed=1), g)
    assert abs(m["height"] - 2.02) < 0.005
    assert abs(m["trim_roll_deg"] - 1.8) < 0.1
    assert abs(m["trim_pitch_deg"] + 1.2) < 0.1
    assert abs(m["lidar_z"] - (g.T("livox_mount")[2, 3] + m["height"] - m["urdf_height"])) < 1e-9
    text = lm.report(m)
    assert 'name="lidar_trim_roll_deg"  value="1.80"' in text


def test_no_ground_is_said_not_guessed(g):
    with pytest.raises(ValueError):
        lm.measure_mount(np.random.default_rng(0).normal(0, 0.3, (500, 3)), g)
