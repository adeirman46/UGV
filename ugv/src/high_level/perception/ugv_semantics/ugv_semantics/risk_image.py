"""Masks + the VLM's table -> a per-pixel risk image. numpy only.

    risk[v, u] = max(risk of every region whose mask covers (u, v))
               = prior                       where no mask does

MAX, not last-writer-wins and not an average. Where SAM 3 says a pixel is both
"dirt trail" (0.1) and "mud puddle" (0.8), the puddle is the one that sinks the
vehicle, and the cautious answer is the safe one. An average would paint the
edge of every hazard as half-safe.

`prior` is for pixels nothing claimed: 0.5, "unknown, not free". The terrain
map adds this to the geometry and never subtracts, so a prior can only make
the vehicle more careful, never less.
"""

from __future__ import annotations

from typing import Dict, Iterable, Tuple

import numpy as np

from .terrain_schema import Region


def pick_prompts(regions, max_n: int, prior: float):
    """The regions SAM is prompted with, at most max_n: each prompt costs SAM 3.1 ~80 ms on the DGX (8 prompts
    took 750 ms on 2026-12-13, ~1 Hz). The preferred surfaces always (the route keeps to them), then the
    ones whose risk is furthest from `prior`, what an unlabelled pixel gets anyway: an obstacle at 1.0 or
    a clear road at 0.0 tells the map a lot, a 0.4 patch next to nothing. The VLM's order breaks ties."""
    regions = list(regions)
    if max_n <= 0 or len(regions) <= max_n:
        return regions
    order = sorted(range(len(regions)),
                   key=lambda i: (not regions[i].preferred, -abs(regions[i].risk - prior), i))
    keep = sorted(order[:max_n])
    return [regions[i] for i in keep]


def compose_risk(shape: Tuple[int, int], masks: Dict[str, np.ndarray],
                 regions: Iterable[Region], prior: float = 0.5
                 ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """-> (risk float32 HxW, preferred uint8 HxW 0/255, owner int16 HxW).

    `owner` is the index (into `regions`) of the region that set each pixel's
    risk, -1 where none did — what the overlay colours by. `preferred` is 255
    where the owning region is one the VLM marked preferred.
    """
    regions = list(regions)
    h, w = shape
    best = np.full((h, w), -1.0, dtype=np.float32)
    owner = np.full((h, w), -1, dtype=np.int16)
    for i, reg in enumerate(regions):
        m = masks.get(reg.label)
        if m is None or not m.any():
            continue
        take = m & (reg.risk > best)
        best[take] = reg.risk
        owner[take] = i
    risk = np.where(owner >= 0, best, np.float32(prior)).astype(np.float32)
    pref_idx = [i for i, r in enumerate(regions) if r.preferred]
    preferred = (np.isin(owner, pref_idx) * 255).astype(np.uint8) if pref_idx \
        else np.zeros((h, w), dtype=np.uint8)
    return risk, preferred, owner


def risk_colormap(risk: np.ndarray) -> np.ndarray:
    """0 green -> 0.5 yellow -> 1 red, uint8 RGB."""
    r = np.clip(risk, 0.0, 1.0)
    red = np.clip(2.0 * r, 0.0, 1.0)
    green = np.clip(2.0 * (1.0 - r), 0.0, 1.0)
    return (np.stack([red, green, np.zeros_like(r)], axis=-1) * 255).astype(np.uint8)


def annotate(img: np.ndarray, masks: Dict[str, np.ndarray], regions: Iterable[Region],
             notes: Dict[str, str] = None) -> np.ndarray:
    """Write "label risk" at the middle of each found region, for a person to read; "label: note" where the
    region has a note (overhead.judge: "overhead 2.6 m", "1.9 m: too low")."""
    from PIL import Image, ImageDraw
    pil = Image.fromarray(img)
    draw = ImageDraw.Draw(pil)
    for reg in regions:
        m = masks.get(reg.label)
        if m is None or not m.any():
            continue
        ys, xs = np.nonzero(m)
        x, y = int(np.median(xs)), int(np.median(ys))
        note = (notes or {}).get(reg.label)
        text = f"{reg.label}: {note}" if note else f"{reg.label} {reg.risk:.1f}"
        w = 6 * len(text) + 6
        draw.rectangle([x - w // 2, y - 8, x + w // 2, y + 8], fill=(0, 0, 0))
        draw.text((x - w // 2 + 3, y - 6), text, fill=(255, 255, 255))
    return np.asarray(pil)


def overlay(rgb: np.ndarray, risk: np.ndarray, owner: np.ndarray, alpha: float = 0.45) -> np.ndarray:
    """The camera image with labelled pixels tinted by risk; unlabelled left as is."""
    out = rgb.astype(np.float32).copy()
    m = owner >= 0
    out[m] = (1 - alpha) * out[m] + alpha * risk_colormap(risk)[m].astype(np.float32)
    return out.astype(np.uint8)
