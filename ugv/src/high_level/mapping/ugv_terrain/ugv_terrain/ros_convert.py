"""ROS messages <-> numpy for the terrain map. Message classes are imported by
the caller and passed in, so this file imports no ROS and its index arithmetic
is testable anywhere.

The two layouts that are easy to get wrong, pinned here:

  OccupancyGrid  row-major, x fastest: data[iy * width + ix], origin = the
                 lower-left corner of cell (0, 0).
  GridMap        Eigen column-major, index (0, 0) at the map's MAX x and MAX y:
                 data[j * rows + i] = cell at x index (rows-1-i), y index (cols-1-j).
"""

from __future__ import annotations

import array

import numpy as np

_PF_DTYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


def as_array(a: np.ndarray, typecode: str) -> array.array:
    """numpy -> array.array, which rclpy assigns to a sequence field without a
    per-element Python loop (a list of 57 600 floats per layer does not)."""
    out = array.array(typecode)
    out.frombytes(np.ascontiguousarray(a).tobytes())
    return out


def cloud_xyz(msg) -> np.ndarray:
    """sensor_msgs/PointCloud2 -> Nx3 float32, NaNs dropped. Vectorised: a
    MID-360 scan is 20k points at 10 Hz, and read_points' per-point Python loop
    costs more than the whole map update."""
    fields = {f.name: f for f in msg.fields}
    if not all(k in fields for k in ("x", "y", "z")):
        raise ValueError("PointCloud2 has no x/y/z")
    endian = ">" if msg.is_bigendian else "<"
    dt = np.dtype({
        "names": ["x", "y", "z"],
        "formats": [endian + _PF_DTYPES[fields[k].datatype] for k in ("x", "y", "z")],
        "offsets": [fields[k].offset for k in ("x", "y", "z")],
        "itemsize": msg.point_step,
    })
    n = msg.width * msg.height
    if msg.row_step == msg.width * msg.point_step:
        arr = np.frombuffer(msg.data, dtype=dt, count=n)
    else:  # padded rows (organised clouds)
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.row_step)
        raw = np.ascontiguousarray(raw[:, :msg.width * msg.point_step])
        arr = np.frombuffer(raw.tobytes(), dtype=dt, count=n)
    xyz = np.stack([arr["x"], arr["y"], arr["z"]], axis=1).astype(np.float32)
    return xyz[np.isfinite(xyz).all(axis=1)]


def transform_to_matrix(t) -> np.ndarray:
    """geometry_msgs/Transform -> 4x4."""
    q = t.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = [t.translation.x, t.translation.y, t.translation.z]
    return T


def occupancy_data(cost: np.ndarray, lethal_at: float = 0.999) -> np.ndarray:
    """cost [ix, iy] in 0..1, NaN unknown -> int8 OccupancyGrid data (flat).

    0..99 graded, 100 lethal, -1 unknown. Nav2's StaticLayer reads exactly
    this, with trinary_costmap: false so the grades survive."""
    occ = np.where(np.isfinite(cost), np.clip(np.round(cost * 99.0), 0, 99), -1).astype(np.int8)
    occ[np.isfinite(cost) & (cost >= lethal_at)] = 100
    return occ.T.ravel()            # [iy, ix] row-major = x fastest


def gridmap_layer(a: np.ndarray) -> np.ndarray:
    """[ix, iy] with (0, 0) at min x/min y -> GridMap's column-major flat data."""
    return np.ascontiguousarray(a[::-1, ::-1].T).ravel().astype(np.float32)


def fill_gridmap(msg_cls, multiarray_cls, dim_cls, header, layers: dict,
                 resolution: float, centre_xy, n: int):
    m = msg_cls()
    m.header = header
    m.info.resolution = float(resolution)
    m.info.length_x = m.info.length_y = float(n * resolution)
    m.info.pose.position.x, m.info.pose.position.y = float(centre_xy[0]), float(centre_xy[1])
    m.info.pose.orientation.w = 1.0
    m.layers = list(layers.keys())
    m.basic_layers = ["elevation"] if "elevation" in layers else []
    m.data = []
    for a in layers.values():
        arr = multiarray_cls()
        arr.layout.dim = [dim_cls(label="column_index", size=n, stride=n * n),
                          dim_cls(label="row_index", size=n, stride=n)]
        arr.data = as_array(gridmap_layer(a), "f")
        m.data.append(arr)
    m.outer_start_index = 0
    m.inner_start_index = 0
    return m
