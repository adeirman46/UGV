#!/usr/bin/env python3
"""Calibrate a camera's lens with a printed checkerboard, live, and write the
ROS camera_info file the capture node loads.

    ./scripts/run/module/camera.sh --calibrate                     the IMX900, fisheye, 9x6 board, 25 mm
    ./scripts/run/module/camera.sh --calibrate --board 8x6 --square 0.030 --model pinhole
    python3 ugv/tools/calib/camera_intrinsics.py --from-images outputs/calib/front   offline, saved views

Why: the terrain map projects SAM 3.1's risk image onto the ground through the
lens. The IMX900's is wide-angle; through a pinhole guess the risk at the edges
of the image lands metres from where it belongs.

How: print a checkerboard (--board is the INNER corners, columns x rows; measure
a square with a ruler for --square), tape it to something flat, and hold it in
front of the camera. Keep it still in many places: every part of the image,
near and far, tilted left, right, up and down. A view is kept by itself when the
board is still and somewhere new (or press space); the grid shows what is
covered. 20 views is plenty. Then:

    c   calibrate — prints the RMS reprojection error (under ~0.5 px is good)
    u   undistorted preview: straight edges should look straight
    s   save the file (ugv_camera/config/calibration/<name>.yaml)
    space  keep this view now      q / Esc  quit

Every kept view is also saved under outputs/calib/<name>/, so --from-images can
calibrate again (another model, a view dropped) without holding the board again.
"""

from __future__ import annotations

import argparse
import glob
import math
import os
import sys
import time

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO = os.path.abspath(os.path.join(_HERE, "..", "..", ".."))
CALIB_DIR = os.path.join(_REPO, "ugv", "src", "high_level", "sensing", "ugv_camera", "config", "calibration")

cv2 = None


def _cv():
    """Ubuntu's OpenCV 4.6 whenever it is there (the container has it), for
    everything: it is the build with a window, and its fisheye.calibrate
    works. OpenCV 5.0's — pip's, in the same container — asserts in
    InitExtrinsics on synthetic boards that 4.6 fits to 0.2 px."""
    global cv2
    if cv2 is None:
        try:
            sys.path.insert(0, os.path.join(_HERE, "..", "semantics"))
            from gui_cv2 import load
            cv2 = load()
        except Exception:  # pragma: no cover - a machine with one normal OpenCV
            import cv2 as _c
            cv2 = _c
    return cv2


# ── the board ───────────────────────────────────────────────────────────────

def board_points(cols: int, rows: int, square: float) -> np.ndarray:
    """Inner corners of the board in its own plane, metres, row by row."""
    g = np.zeros((rows * cols, 3), np.float64)
    g[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square
    return g


def find_corners(gray: np.ndarray, board, scale: float = 2.0):
    """Corners at FULL resolution, or None. Found on a downscaled copy (a
    2064x1552 frame is slow to search), refined on the original."""
    c = _cv()
    small = gray if scale <= 1 else c.resize(gray, None, fx=1 / scale, fy=1 / scale,
                                             interpolation=c.INTER_AREA)
    found, corners = c.findChessboardCornersSB(small, board, flags=c.CALIB_CB_NORMALIZE_IMAGE)
    if not found:
        return None
    pts = (corners.reshape(-1, 1, 2) * max(scale, 1.0)).astype(np.float32)
    pts = c.cornerSubPix(gray, pts, (5, 5), (-1, -1),
                         (c.TERM_CRITERIA_EPS + c.TERM_CRITERIA_MAX_ITER, 30, 0.01))
    return pts.reshape(-1, 2)


def view_key(corners: np.ndarray, board, size) -> tuple:
    """Where the board is, how big and how tilted — binned, so a new view has
    to add something the calibration has not seen."""
    w, h = size
    cols, rows = board
    q = corners.reshape(rows, cols, 2)
    cx, cy = corners.mean(axis=0)
    area = _cv().contourArea(np.array([q[0, 0], q[0, -1], q[-1, -1], q[-1, 0]], np.float32))
    scale = math.sqrt(max(area, 1.0)) / math.hypot(w, h)
    top, bottom = np.linalg.norm(q[0, -1] - q[0, 0]), np.linalg.norm(q[-1, -1] - q[-1, 0])
    left, right = np.linalg.norm(q[-1, 0] - q[0, 0]), np.linalg.norm(q[-1, -1] - q[0, -1])
    tilt_x = (top - bottom) / max(top, bottom)          # leaning towards / away
    tilt_y = (left - right) / max(left, right)
    return (min(3, int(4 * cx / w)), min(2, int(3 * cy / h)), min(2, int(scale / 0.12)),
            int(np.clip(round(tilt_x / 0.15), -1, 1)), int(np.clip(round(tilt_y / 0.15), -1, 1)))


# ── the calibration ─────────────────────────────────────────────────────────

def calibrate(objects, images, size, model: str = "fisheye"):
    """(K 3x3, D, rms px, ROS distortion_model). model: fisheye | pinhole."""
    c = _cv()
    if model == "fisheye":
        objp = [o.reshape(1, -1, 3).astype(np.float64) for o in objects]
        imgp = [i.reshape(1, -1, 2).astype(np.float64) for i in images]
        K, D = np.zeros((3, 3)), np.zeros((4, 1))
        # OpenCV 4 keeps these under cv2.fisheye, OpenCV 5 in cv2 itself.
        ns = c.fisheye if hasattr(c.fisheye, "CALIB_RECOMPUTE_EXTRINSIC") else c
        flags = ns.CALIB_RECOMPUTE_EXTRINSIC | ns.CALIB_FIX_SKEW
        rms, K, D, _, _ = c.fisheye.calibrate(
            objp, imgp, tuple(size), K, D, flags=flags,
            criteria=(c.TERM_CRITERIA_COUNT + c.TERM_CRITERIA_EPS, 200, 1e-9))
        return K, D.ravel(), float(rms), "equidistant"
    rms, K, D, _, _ = c.calibrateCamera([o.astype(np.float32) for o in objects],
                                        [i.reshape(-1, 1, 2).astype(np.float32) for i in images],
                                        tuple(size), None, None)
    return K, D.ravel()[:5], float(rms), "plumb_bob"


def write_camera_info(path: str, name: str, size, K, D, model: str, rms: float, views: int) -> None:
    """ROS camera_info YAML, camera_calibration's own layout."""
    w, h = size
    k = [float(v) for v in np.asarray(K).ravel()]
    d = [float(v) for v in np.asarray(D).ravel()]
    p = [k[0], 0.0, k[2], 0.0, 0.0, k[4], k[5], 0.0, 0.0, 0.0, 1.0, 0.0]

    def row(vals):
        return "[" + ", ".join(f"{v:.8g}" for v in vals) + "]"
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w") as f:
        f.write(f"# {name}: calibrated {time.strftime('%Y-%m-%d %H:%M')} with "
                f"ugv/tools/calib/camera_intrinsics.py\n"
                f"# {views} views, RMS reprojection error {rms:.3f} px, model {model}.\n"
                f"# The capture node scales this to whatever size it streams (same aspect).\n")
        f.write(f"image_width: {w}\nimage_height: {h}\ncamera_name: {name}\n")
        f.write(f"camera_matrix:\n  rows: 3\n  cols: 3\n  data: {row(k)}\n")
        f.write(f"distortion_model: {model}\n")
        f.write(f"distortion_coefficients:\n  rows: 1\n  cols: {len(d)}\n  data: {row(d)}\n")
        f.write("rectification_matrix:\n  rows: 3\n  cols: 3\n  data: [1, 0, 0, 0, 1, 0, 0, 0, 1]\n")
        f.write(f"projection_matrix:\n  rows: 3\n  cols: 4\n  data: {row(p)}\n")


def undistort_maps(K, D, model, size, balance=0.6):
    c = _cv()
    if model == "equidistant":
        Kn = c.fisheye.estimateNewCameraMatrixForUndistortRectify(K, D.reshape(4, 1), size, np.eye(3),
                                                                  balance=balance)
        return c.fisheye.initUndistortRectifyMap(K, D.reshape(4, 1), np.eye(3), Kn, size, c.CV_16SC2)
    Kn, _ = c.getOptimalNewCameraMatrix(K, D, size, balance)
    return c.initUndistortRectifyMap(K, D, None, Kn, size, c.CV_16SC2)


# ── live ────────────────────────────────────────────────────────────────────

def _text(img, s, org, scale=0.6, col=(255, 255, 255)):
    c = _cv()
    (tw, th), _ = c.getTextSize(s, c.FONT_HERSHEY_SIMPLEX, scale, 1)
    c.rectangle(img, (org[0] - 4, org[1] - th - 6), (org[0] + tw + 4, org[1] + 6), (0, 0, 0), -1)
    c.putText(img, s, org, c.FONT_HERSHEY_SIMPLEX, scale, col, 1, c.LINE_AA)


def run_live(args, board, obj) -> int:
    c = _cv()
    dev = int(args.device) if str(args.device).isdigit() else args.device
    cap = c.VideoCapture(dev, c.CAP_V4L2)
    if not cap.isOpened():
        print(f"cannot open {args.device} (another program may have it)")
        return 2
    keep_dir = os.path.join(_REPO, "outputs", "calib", args.name)
    os.makedirs(keep_dir, exist_ok=True)
    title = f"calibrate {args.name} - {args.model}"
    c.namedWindow(title, c.WINDOW_AUTOSIZE | c.WINDOW_GUI_NORMAL)
    images, keys, outlines = [], {}, []
    prev, still = None, 0
    result, maps, show_undist, size, msg = None, None, False, None, ""
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            size = (frame.shape[1], frame.shape[0])
            gray = c.cvtColor(frame, c.COLOR_BGR2GRAY)
            corners = find_corners(gray, board)
            if corners is not None and prev is not None and prev.shape == corners.shape:
                still = still + 1 if np.abs(corners - prev).max() < 2.0 else 0
            else:
                still = 0
            prev = corners
            key = None
            take = False
            if corners is not None:
                key = view_key(corners, board, size)
                take = still >= 2 and keys.get(key, 0) < 1

            k = c.waitKey(1) & 0xFF
            if k == ord(" ") and corners is not None:
                take = True
            if take:
                images.append(corners.copy())
                keys[key] = keys.get(key, 0) + 1
                outlines.append(corners.reshape(board[1], board[0], 2)[[0, 0, -1, -1], [0, -1, -1, 0]])
                c.imwrite(os.path.join(keep_dir, f"view_{len(images):03d}.png"), frame)
                still = -3                          # a moment before the next one
                msg = f"kept view {len(images)}"
            if k == ord("c"):
                if len(images) < args.min_views:
                    msg = f"need {args.min_views} views, have {len(images)}"
                else:
                    try:
                        result = calibrate([obj] * len(images), images, size, args.model)
                        maps = undistort_maps(result[0], result[1], result[3], size)
                        msg = f"RMS {result[2]:.3f} px over {len(images)} views — u to check, s to save"
                        print(msg, flush=True)
                    except c.error as exc:
                        msg = f"calibration failed: {str(exc).splitlines()[-1][:80]}"
                        print(msg, flush=True)
            if k == ord("u") and maps is not None:
                show_undist = not show_undist
            if k == ord("s") and result is not None:
                write_camera_info(args.out, args.name, size, result[0], result[1], result[3],
                                  result[2], len(images))
                msg = f"saved {os.path.relpath(args.out, _REPO)}"
                print(msg, flush=True)
            if k in (ord("q"), 27):
                break

            view = c.remap(frame, maps[0], maps[1], c.INTER_LINEAR) if show_undist else frame.copy()
            if not show_undist:
                for q in outlines:
                    c.polylines(view, [q.astype(np.int32)], True, (0, 160, 0), 2, c.LINE_AA)
                if corners is not None:
                    c.drawChessboardCorners(view, board, corners.reshape(-1, 1, 2), True)
            s = args.view_width / view.shape[1]
            view = c.resize(view, None, fx=s, fy=s, interpolation=c.INTER_AREA)
            state = ("board found" + (", hold still" if 0 <= still < 2 else "")) if corners is not None \
                else "no board in view"
            _text(view, f"views {len(images)}/{args.min_views}   {state}", (12, 28))
            _text(view, msg or "space keep  c calibrate  u undistort  s save  q quit", (12, 58), 0.5,
                  (180, 255, 180) if result else (220, 220, 220))
            if show_undist:
                _text(view, "UNDISTORTED", (12, view.shape[0] - 14), 0.6, (0, 220, 255))
            c.imshow(title, view)
            if c.getWindowProperty(title, c.WND_PROP_VISIBLE) < 1:
                break
    finally:
        cap.release()
        c.destroyAllWindows()
    return 0


def run_offline(args, board, obj) -> int:
    c = _cv()
    files = sorted(glob.glob(os.path.join(args.from_images, "*.png")) +
                   glob.glob(os.path.join(args.from_images, "*.jpg")))
    images, size = [], None
    for f in files:
        gray = c.imread(f, c.IMREAD_GRAYSCALE)
        size = (gray.shape[1], gray.shape[0])
        corners = find_corners(gray, board)
        print(f"  {os.path.basename(f)}: {'board' if corners is not None else 'no board'}")
        if corners is not None:
            images.append(corners)
    if len(images) < args.min_views:
        print(f"only {len(images)} usable views (need {args.min_views})")
        return 2
    K, D, rms, model = calibrate([obj] * len(images), images, size, args.model)
    print(f"RMS {rms:.3f} px over {len(images)} views; fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} "
          f"cx {K[0, 2]:.1f} cy {K[1, 2]:.1f}; D {np.round(D, 5).tolist()}")
    write_camera_info(args.out, args.name, size, K, D, model, rms, len(images))
    print(f"wrote {os.path.relpath(args.out, _REPO)}")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--device", default="0")
    ap.add_argument("--name", default="front", help="camera name: writes <name>.yaml (default front)")
    ap.add_argument("--board", default="9x6", help="INNER corners, columns x rows (default 9x6)")
    ap.add_argument("--square", type=float, default=0.025, help="square edge, metres (default 0.025)")
    ap.add_argument("--model", choices=("fisheye", "pinhole"), default="fisheye")
    ap.add_argument("--min-views", type=int, default=15)
    ap.add_argument("--out", default="", help="default: ugv_camera/config/calibration/<name>.yaml")
    ap.add_argument("--from-images", default="", help="calibrate from saved views instead of live")
    ap.add_argument("--view-width", type=int, default=1000)
    args = ap.parse_args()
    cols, rows = (int(v) for v in args.board.lower().split("x"))
    board = (cols, rows)
    obj = board_points(cols, rows, args.square)
    args.out = args.out or os.path.join(CALIB_DIR, f"{args.name}.yaml")
    _cv()
    if args.from_images:
        return run_offline(args, board, obj)
    return run_live(args, board, obj)


if __name__ == "__main__":
    sys.exit(main())
