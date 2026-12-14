#!/usr/bin/env python3
"""Figures for docs/autonomy/autonomy.tex, from the real code (ugv_mission/vision_path.py,
ugv_localization/dead_reckoning.py) and data captured on the vehicle on 2026-12-13.

Run inside the stack container (it has matplotlib):
    python3 /workspace/docs/autonomy/make_figures.py [--data DIR]
DIR holds what was captured live: doc_pref.npy, doc_risk.npy, doc_info.json, doc_v6x.json (default /tmp).
"""

import argparse
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "ugv/src/high_level/navigation/ugv_mission"))
sys.path.insert(0, os.path.join(ROOT, "ugv/src/high_level/localization/ugv_localization"))
from ugv_mission.vision_path import GroundProjector, RoadMemory, centerline  # noqa: E402
from ugv_localization.dead_reckoning import DeadReckoning  # noqa: E402

OUT = os.path.join(os.path.dirname(__file__), "figures")
VEH_L, VEH_W = 2.583, 1.570                      # spec sheet


def _vehicle(ax, x=0.0, y=0.0, yaw=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(-VEH_L / 2, -VEH_W / 2), (VEH_L / 2, -VEH_W / 2), (VEH_L / 2, VEH_W / 2), (-VEH_L / 2, VEH_W / 2)]
    pts = [(x + c * a - s * b, y + s * a + c * b) for a, b in pts]
    ax.add_patch(plt.Polygon(pts, closed=True, fc="#ff8c00", ec="k", lw=1, zorder=5))


def _camera_R(pitch_deg: float = 5.5) -> np.ndarray:
    """The URDF's front_camera_optical_frame is x-ahead (body), pitched down: optical -> body -> ground."""
    p = math.radians(pitch_deg)
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    r0 = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
    return ry @ r0


def fig_bev_live(data: str) -> None:
    pref = np.load(os.path.join(data, "doc_pref.npy"))
    risk = np.load(os.path.join(data, "doc_risk.npy"))
    info = json.load(open(os.path.join(data, "doc_info.json")))
    k = info["k"]
    proj = GroundProjector(k[0], k[4], k[2], k[5], pref.shape, _camera_R(), (-0.85, 0.0, 2.029), stride=2,
                           x_max=16.0)
    xy, road = proj.project(pref)
    _, r = proj.project(risk)
    road = road >= 128
    block = (r >= 0.9) & ~road
    mem = RoadMemory(res=0.25, size_m=40.0)
    mem.update(xy, road.astype(float), block.astype(float), (0.0, 0.0))
    vp = centerline(mem, (0.0, 0.0, 0.0), None)
    fig, ax = plt.subplots(figsize=(6.2, 5.2))
    other = ~road & ~block
    ax.scatter(xy[other, 1], xy[other, 0], s=1, c="#bbbbbb", label="seen, not road")
    ax.scatter(xy[road, 1], xy[road, 0], s=1, c="#2ca02c", label="road (SAM: preferred)")
    ax.scatter(xy[block, 1], xy[block, 0], s=1, c="#d62728", label="blocked (risk $\\geq$ 0.9)")
    if vp.points:
        ax.plot([p[1] for p in vp.points], [p[0] for p in vp.points], c="#e6b800", lw=3, label="vision path")
    ax.add_patch(Rectangle((-VEH_W / 2, -VEH_L / 2), VEH_W, VEH_L, fc="#ff8c00", ec="k", zorder=5))
    ax.set_xlabel("y, left of the vehicle [m]  (drawn mirrored: left is left)")
    ax.set_ylabel("x, ahead of the vehicle [m]")
    ax.invert_xaxis()
    ax.set_aspect("equal")
    ax.set_xlim(8, -8)
    ax.set_ylim(-2, 16)
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right", markerscale=8, fontsize=8)
    ax.set_title(f"One SAM mask on the ground (path ends: {vp.end})", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "bev_live.pdf"))
    plt.close(fig)
    print("bev_live: path", len(vp.points), "points, end", vp.end)


def _memory(fn):
    mem = RoadMemory()
    xs = np.arange(-5, 30, mem.res / 2)
    ys = np.arange(-15, 15, mem.res / 2)
    X, Y = np.meshgrid(xs, ys)
    X, Y = X.ravel(), Y.ravel()
    road, block = fn(X, Y)
    mem.update(np.stack([X, Y], 1), road.astype(float), block.astype(float), (10.0, 0.0))
    return mem


def fig_vision_cases() -> None:
    def fork(X, Y):
        trunk = (X < 6) & (np.abs(Y) < 2.0)
        left = (X >= 6) & (np.abs(Y - (X - 6) * 0.6 - 2.5) < 1.5)
        right = (X >= 6) & (np.abs(Y + (X - 6) * 0.6 + 2.5) < 1.5)
        return trunk | left | right, np.zeros_like(X)
    cases = [
        ("Road 0.8 m to the left: it moves over", lambda X, Y: ((Y > -1.2) & (Y < 2.8), np.zeros_like(X)), None),
        ("Fork, GPS goal to the right", fork, (25.0, -14.0)),
        ("Open yard, goal to the left: towards it,\nclear of the edge", lambda X, Y: ((Y > -10) & (Y < 3.0), np.zeros_like(X)),
         (20.0, 12.0)),
        ("A person across the road: the path ends\nbefore it (the controller stops)",
         lambda X, Y: (np.abs(Y) < 2.0, (X > 9) & (X < 10.5) & (np.abs(Y) < 2.5)), None),
    ]
    fig, axes = plt.subplots(1, 4, figsize=(13, 4.2))
    for ax, (title, fn, goal) in zip(axes, cases):
        mem = _memory(fn)
        img = np.full(mem.road.shape + (3,), 0.55)
        seen = ~np.isnan(mem.road)
        img[seen] = 0.15
        img[seen & (np.nan_to_num(mem.road) >= 0.5)] = 0.95
        img[mem.block >= 0.5] = (0.85, 0.15, 0.15)
        # rows = x (ahead), columns = y (left); the axis is then shown left-is-left by set_xlim(10, -10)
        ax.imshow(np.transpose(img, (1, 0, 2)), origin="lower", interpolation="nearest",
                  extent=(mem.oy, mem.oy + mem.n * mem.res, mem.ox, mem.ox + mem.n * mem.res))
        vp = centerline(mem, (0.0, 0.0, 0.0), goal)
        ax.plot([p[1] for p in vp.points], [p[0] for p in vp.points], c="#e6b800", lw=3)
        if goal:
            ax.annotate("goal", xy=(max(min(goal[1], 9), -9), min(goal[0], 17)), color="#1f77b4", fontsize=9,
                        ha="center")
            ax.plot([0, goal[1]], [0, goal[0]], ls=":", c="#1f77b4")
        _vehicle_top(ax)
        ax.set_xlim(10, -10)
        ax.set_ylim(-3, 18)
        ax.set_aspect("equal")
        ax.set_title(title, fontsize=9)
        ax.set_xlabel("left [m]")
    axes[0].set_ylabel("ahead [m]")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "vision_cases.png"), dpi=200)   # PNG: viewers smooth a PDF raster
    plt.close(fig)


def _vehicle_top(ax):
    ax.add_patch(Rectangle((-VEH_W / 2, -VEH_L / 2), VEH_W, VEH_L, fc="#ff8c00", ec="k", zorder=5))


def fig_dead_reckoning(data: str) -> None:
    rows = json.load(open(os.path.join(data, "doc_v6x.json")))
    t0 = rows[0][0]
    naive = [(0.0, 0.0)]
    dr = DeadReckoning()
    gated = []
    last = t0
    for t, vx, vy, yaw in rows:
        dt = t - last
        last = t
        yaw = yaw or 0.0
        x, y = naive[-1]
        naive.append((x + (vx * math.cos(yaw) - vy * math.sin(yaw)) * dt, y + (vx * math.sin(yaw) + vy * math.cos(yaw)) * dt))
        dr.heading(yaw)
        dr.speed(vx, t)
        dr.throttle(0.0, t)
        dr.dashboard(0.0, t)
        gated.append(dr.step(t)[:2])
    ts = [r[0] - t0 for r in rows]
    dn = [math.hypot(*p) for p in naive[1:]]
    dg = [math.hypot(*p) for p in gated]
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.4))
    a1.plot(ts, [r[1] * 3.6 for r in rows], label="forward", lw=1)
    a1.plot(ts, [r[2] * 3.6 for r in rows], label="sideways", lw=1)
    a1.set_xlabel("time [s]")
    a1.set_ylabel("V6X velocity [km/h]")
    a1.set_title("Parked under the carport: the V6X's velocity", fontsize=10)
    a1.legend(fontsize=8)
    a1.grid(alpha=0.3)
    a2.plot(ts, dn, label="integrating the V6X velocity as is", c="#d62728")
    a2.plot(ts, dg, label="odom_node (moves only when driven)", c="#2ca02c", lw=2)
    a2.set_xlabel("time [s]")
    a2.set_ylabel("apparent distance moved [m]")
    a2.set_title("Drift while parked", fontsize=10)
    a2.legend(fontsize=8)
    a2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "dead_reckoning.pdf"))
    plt.close(fig)
    print(f"dead reckoning: naive drift {dn[-1]:.2f} m in {ts[-1]:.0f} s, odom_node {dg[-1]:.3f} m")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default="/tmp")
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    fig_vision_cases()
    fig_bev_live(a.data)
    fig_dead_reckoning(a.data)


if __name__ == "__main__":
    main()
