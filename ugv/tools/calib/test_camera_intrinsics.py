"""The calibration maths on boards with a known answer, and the file it writes
as the capture node reads it. No camera, no window.

    python3 -m pytest ugv/tools/calib -q          (in the container)
"""

import math
import os
import sys

import numpy as np
import pytest

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _HERE)
import camera_intrinsics as ci  # noqa: E402

cv2 = ci._cv()          # the same OpenCV the tool calibrates with (Ubuntu's 4.6)

SIZE = (2064, 1552)                       # the IMX900's only mode at USB 2.0
K_TRUE = np.array([[620.0, 0.0, 1030.0], [0.0, 618.0, 778.0], [0.0, 0.0, 1.0]])
D_FISH = np.array([0.04, -0.012, 0.003, -0.0005])


def _views(n=24, seed=1):
    """A 9x6 board, 25 mm squares, in n poses that cover the image — imaged
    through the true fisheye, with 0.15 px of noise."""
    rng = np.random.default_rng(seed)
    obj = ci.board_points(9, 6, 0.025)
    obj_c = obj - obj.mean(axis=0)
    imgs = []
    while len(imgs) < n:
        rvec = rng.uniform(-0.6, 0.6, 3)
        tvec = np.array([rng.uniform(-0.25, 0.25), rng.uniform(-0.18, 0.18), rng.uniform(0.25, 0.6)])
        p, _ = cv2.fisheye.projectPoints(obj_c.reshape(1, -1, 3), rvec.reshape(3, 1),
                                         tvec.reshape(3, 1), K_TRUE, D_FISH.reshape(4, 1))
        p = p.reshape(-1, 2)
        if (p[:, 0] < 5).any() or (p[:, 1] < 5).any() or (p[:, 0] > SIZE[0] - 5).any() \
                or (p[:, 1] > SIZE[1] - 5).any():
            continue
        imgs.append(p + rng.normal(0, 0.15, p.shape))
    return [obj_c] * n, imgs


def test_fisheye_calibration_recovers_the_lens():
    objs, imgs = _views()
    K, D, rms, model = ci.calibrate(objs, imgs, SIZE, "fisheye")
    assert model == "equidistant"
    assert rms < 0.3
    assert np.allclose(K[0, 0], K_TRUE[0, 0], rtol=0.01) and np.allclose(K[1, 1], K_TRUE[1, 1], rtol=0.01)
    assert abs(K[0, 2] - K_TRUE[0, 2]) < 3 and abs(K[1, 2] - K_TRUE[1, 2]) < 3
    # The lens, not the numbers: where a 60-degree ray lands, to a pixel.
    ray = np.array([[[math.tan(math.radians(60)), 0.0, 1.0]]])
    z = np.zeros((3, 1))
    a, _ = cv2.fisheye.projectPoints(ray, z, z, K, D.reshape(4, 1))
    b, _ = cv2.fisheye.projectPoints(ray, z, z, K_TRUE, D_FISH.reshape(4, 1))
    assert np.linalg.norm(a - b) < 1.5


def test_the_file_is_what_the_capture_node_loads(tmp_path):
    objs, imgs = _views(18)
    K, D, rms, model = ci.calibrate(objs, imgs, SIZE, "fisheye")
    path = str(tmp_path / "front.yaml")
    ci.write_camera_info(path, "front", SIZE, K, D, model, rms, 18)
    sys.path.insert(0, os.path.join(_HERE, "..", "..", "src", "high_level", "sensing", "ugv_camera",
                                    "scripts"))
    try:
        from capture_node import load_calibration
    except ImportError as exc:                       # no rclpy outside the container
        pytest.skip(f"capture_node needs ROS: {exc}")
    c = load_calibration(path)
    assert (c["width"], c["height"], c["model"]) == (SIZE[0], SIZE[1], "equidistant")
    assert np.allclose(c["K"], K.ravel(), rtol=1e-6) and np.allclose(c["D"], D, rtol=1e-5)


def test_a_placeholder_is_refused():
    sys.path.insert(0, os.path.join(_HERE, "..", "..", "src", "high_level", "sensing", "ugv_camera",
                                    "scripts"))
    try:
        from capture_node import load_calibration
    except ImportError as exc:
        pytest.skip(f"capture_node needs ROS: {exc}")
    with pytest.raises(ValueError, match="placeholder"):
        load_calibration(os.path.join(ci.CALIB_DIR, "front.yaml"))


def test_view_keys_tell_poses_apart():
    objs, imgs = _views(8, seed=3)
    keys = {ci.view_key(i, (9, 6), SIZE) for i in imgs}
    assert len(keys) >= 5
