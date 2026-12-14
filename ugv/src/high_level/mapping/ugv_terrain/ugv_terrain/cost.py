"""Stage D's cost: geometry from the elevation map, and the max with semantics.

    geo = geometric_layers(elevation, valid, resolution, limits)
    cost = fuse(geo["geometric_cost"], valid, risk, risk_ok, limits)

The plan's rules, as code:

  * Geometric cost per cell from slope, step height and roughness against the
    vehicle's limits (max pitch/roll, max climbable step). Lethal (1.0) at a
    limit; (value / limit) ** cost_exponent below it.
  * Final cost = max(geometric, semantic). The semantic layer can only ADD:
    a VLM that calls a log "trail" cannot make the log's cell cheaper than its
    height already made it.
  * The semantic cost is GRADED from the VLM's risk (semantic_cost): a small
    risk costs little, a hazard a lot, and only "never" (semantic_lethal_risk)
    is lethal. With the risk as the cost 1:1, a puddle at 0.8 cost more than
    driving 0.3 m from a parked vehicle (the inflation's cost there), and the
    planner chose the vehicle (2026-12-10). Geometry is what stops collisions.
  * No LiDAR return is UNKNOWN (NaN), not free — still water often returns
    nothing. Such a cell takes its semantic cost only when the camera calls it
    a hazard at least `semantic_unknown_threshold` bad; otherwise it stays unknown.

2-D arrays in any layout (the layers are symmetric in x and y). Array-module
agnostic: numpy + scipy.ndimage, or CuPy + cupyx.scipy.ndimage.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict

import numpy as np

from ugv_terrain.projection import array_module


@dataclass
class CostLimits:
    max_slope_deg: float = 25.0           # lethal above this (pitch/roll limit)
    slope_window_cells: int = 2           # 5x5 smoothing before the gradient
    max_step_m: float = 0.20              # lethal step within a 3x3 window
    max_roughness_m: float = 0.08         # lethal residual roughness (std)
    roughness_window_cells: int = 2
    cost_exponent: float = 2.0            # cost = ratio^2: half the limit costs 0.25
    semantic_unknown_threshold: float = 0.7
    # semantic cost = semantic_weight * risk ** semantic_exponent; lethal from semantic_lethal_risk.
    # risk 0.2 (a small puddle) -> 0.07, 0.4 -> 0.19, 0.6 -> 0.35, 0.8 (mud) -> 0.54, >= 0.95 -> 1.0
    semantic_weight: float = 0.75
    semantic_exponent: float = 1.5
    semantic_lethal_risk: float = 0.95
    # On ground the LiDAR sees, the camera alone makes a cell at most this costly: never a wall. A solid thing's
    # SAM mask, projected on the ground, reaches a metre or two past the thing itself (2026-12-10: a parked
    # vehicle's halo walled the road 5 m ahead and MPPI would not drive); the LiDAR's own cells are the wall.
    # ROAM's split: the VLM gives priors, the elevation map the physical limits. No-return hazards (water)
    # keep their full semantic cost.
    semantic_cap_on_ground: float = 0.8


def _ndi(xp):
    if xp is np:
        import scipy.ndimage as ndi
    else:
        import cupyx.scipy.ndimage as ndi
    return ndi


def _box_sum(xp, t, r: int):
    """Sum over a (2r+1)^2 window, zero outside the grid."""
    k = 2 * r + 1
    return _ndi(xp).uniform_filter(t, size=k, mode="constant", cval=0.0) * float(k * k)


def _masked_mean(xp, t, mask, r: int):
    """Mean of the masked cells in a (2r+1)^2 window, and how many there were."""
    s = _box_sum(xp, xp.where(mask, t, 0.0), r)
    c = _box_sum(xp, mask.astype(t.dtype), r)
    return s / xp.maximum(c, 1.0), c


def _gradient(xp, z, res: float):
    """Central differences along both axes; NaN where a neighbour is unknown."""
    ga = xp.full_like(z, xp.nan)
    gb = xp.full_like(z, xp.nan)
    ga[1:-1, :] = (z[2:, :] - z[:-2, :]) / (2 * res)
    gb[:, 1:-1] = (z[:, 2:] - z[:, :-2]) / (2 * res)
    return ga, gb


def geometric_layers(elevation, valid, resolution: float, lim: CostLimits) -> Dict[str, object]:
    """Slope (deg), step (m), roughness (m) and the geometric cost (0..1).
    NaN where the cell has no height."""
    xp = array_module(elevation)
    ndi = _ndi(xp)
    nan = xp.float32(np.nan)
    e = xp.where(valid, elevation, 0.0).astype(xp.float32)

    # Slope: gradient of a masked box-smoothed surface.
    smooth, cnt = _masked_mean(xp, e, valid, lim.slope_window_cells)
    surf = xp.where(cnt > 0.5, smooth, nan)
    ga, gb = _gradient(xp, surf, resolution)
    slope = xp.degrees(xp.arctan(xp.sqrt(ga * ga + gb * gb)))

    # Step: highest minus lowest known cell in the 3x3 around each cell. On a
    # 25 deg slope that is 0.09 m at 0.10 m cells, under the 0.20 m limit; a
    # 0.2 m kerb or log is at the limit by itself.
    hi = ndi.maximum_filter(xp.where(valid, e, -1e9), size=3, mode="constant", cval=-1e9)
    lo = -ndi.maximum_filter(xp.where(valid, -e, -1e9), size=3, mode="constant", cval=-1e9)
    step = xp.where(valid, hi - lo, nan)

    # Roughness: std of the residual from the smoothed surface.
    resid = xp.where(valid, e - xp.nan_to_num(surf), 0.0)
    m2, _ = _masked_mean(xp, resid * resid, valid, lim.roughness_window_cells)
    rough = xp.where(valid, xp.sqrt(xp.maximum(m2, 0.0)), nan)

    ratio = xp.maximum(xp.maximum(xp.nan_to_num(slope / lim.max_slope_deg, nan=0.0),
                                  xp.nan_to_num(step / lim.max_step_m, nan=0.0)),
                       xp.nan_to_num(rough / lim.max_roughness_m, nan=0.0))
    geo = xp.where(ratio >= 1.0, 1.0, xp.clip(ratio, 0.0, 1.0) ** lim.cost_exponent)
    geo = xp.where(valid, geo, nan).astype(xp.float32)
    return {"slope": xp.where(valid, slope, nan), "step": step, "roughness": rough,
            "geometric_cost": geo}


def semantic_cost(risk, lim: CostLimits):
    """The VLM's risk (0..1) as cost: graded, lethal only from semantic_lethal_risk."""
    xp = array_module(risk)
    r = xp.clip(xp.nan_to_num(risk, nan=0.0), 0.0, 1.0)
    graded = lim.semantic_weight * r ** lim.semantic_exponent
    return xp.where(r >= lim.semantic_lethal_risk, 1.0, xp.minimum(graded, 1.0)).astype(xp.float32)


def fuse(geometric, valid, risk, risk_ok, lim: CostLimits):
    """max(geometric, semantic) where there is geometry; the semantic hazard
    alone where there is none and it is bad enough; NaN (unknown) otherwise."""
    xp = array_module(geometric)
    sc = semantic_cost(risk, lim)
    sem = xp.where(risk_ok, xp.minimum(sc, lim.semantic_cap_on_ground), 0.0)
    both = xp.maximum(xp.nan_to_num(geometric, nan=0.0), sem)
    hazard = ~valid & risk_ok & (risk >= lim.semantic_unknown_threshold)
    return xp.where(valid, both, xp.where(hazard, sc, xp.float32(np.nan))).astype(xp.float32)
