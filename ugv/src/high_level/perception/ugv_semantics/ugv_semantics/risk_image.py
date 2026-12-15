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


# A quiet, distinct palette (RGB); a label keeps its colour from frame to frame (by its name).
LABEL_PALETTE = [(78, 121, 167), (242, 142, 43), (225, 87, 89), (118, 183, 178), (89, 161, 79), (237, 201, 72),
                 (176, 122, 161), (255, 157, 167), (156, 117, 95), (186, 176, 172), (31, 119, 180), (174, 199, 232),
                 (152, 223, 138), (197, 176, 213), (196, 156, 148), (219, 219, 141), (158, 218, 229), (255, 187, 120)]
FIXED_COLOURS = {"sky": (135, 190, 235), "tree": (34, 120, 50), "trees": (34, 120, 50), "building": (150, 150, 160),
                 "water": (40, 90, 200), "other": (90, 90, 90), "person": (240, 60, 200), "car": (230, 60, 60),
                 "truck": (200, 40, 40), "grass": (120, 200, 70)}


# by what a label is about, whatever the VLM's wording ("parked military vehicle" is a vehicle: red)
KIND_COLOURS = [(("vehicle", "car", "truck", "tank", "bus", "motor", "bike", "bicycle"), (225, 70, 70)),
                (("person", "people", "pedestrian", "human", "man", "woman"), (240, 60, 200)),
                (("water", "puddle", "pond", "flood", "river", "stream"), (40, 110, 220)),
                (("road", "asphalt", "concrete", "paved", "pavement", "street", "tarmac", "path", "lane",
                  "driveway", "track"), (110, 150, 185)),
                (("dirt", "gravel", "mud", "soil", "sand", "trail"), (176, 130, 80)),
                (("grass", "lawn", "meadow", "turf", "shoulder", "verge"), (130, 205, 80)),
                (("tree", "foliage", "bush", "shrub", "hedge", "forest", "leaves", "vegetation"), (34, 120, 50)),
                (("building", "wall", "house", "roof", "door", "window", "fence", "gate"), (150, 150, 165)),
                (("sky", "cloud"), (135, 190, 235)),
                (("pole", "post", "sign", "rock", "stone", "log", "curb", "barrier"), (240, 170, 50))]


def label_colour(label: str):
    if label in FIXED_COLOURS:
        return FIXED_COLOURS[label]
    low = label.lower()
    for words, colour in KIND_COLOURS:
        if any(w in low for w in words):
            return colour
    h = 0
    for ch in label:
        h = (h * 131 + ord(ch)) & 0xFFFFFFFF
    return LABEL_PALETTE[h % len(LABEL_PALETTE)]


def label_view(rgb: np.ndarray, label_map: np.ndarray, vocab, alpha: float = 0.55, min_share: float = 0.005):
    """Every pixel coloured by its label (SAN's argmax), its name written on its biggest piece:
    -> (RGB image, [{"label", "rgb", "share"}] largest first). 2026-12-14: "jalanin SAN yang semua label,
    jangan cuma hijau dan merah aja" (the risk overlay shows only how safe, not what it is)."""
    import cv2
    h, w = label_map.shape
    colours = np.array([label_colour(v) for v in vocab], np.uint8)
    tint = colours[np.clip(label_map, 0, len(vocab) - 1)]
    out = (rgb.astype(np.float32) * (1 - alpha) + tint.astype(np.float32) * alpha).astype(np.uint8)
    legend = []
    shares = np.bincount(label_map.ravel(), minlength=len(vocab)) / float(label_map.size)
    for i in np.argsort(-shares):
        if shares[i] < min_share:
            continue
        legend.append({"label": vocab[i], "rgb": [int(c) for c in colours[i]], "share": round(float(shares[i]), 3)})
        m = (label_map == i).astype(np.uint8)
        n, lab, stats, cent = cv2.connectedComponentsWithStats(m, connectivity=8)
        if n <= 1:
            continue
        k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        if stats[k, cv2.CC_STAT_AREA] < 0.01 * label_map.size:
            continue
        cx, cy = int(cent[k][0]), int(cent[k][1])
        text = vocab[i]
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        x0, y0 = max(2, min(w - tw - 8, cx - tw // 2)), max(th + 6, min(h - 4, cy))
        cv2.rectangle(out, (x0 - 4, y0 - th - 5), (x0 + tw + 4, y0 + 4), (20, 20, 20), -1)
        cv2.rectangle(out, (x0 - 4, y0 - th - 5), (x0 + tw + 4, y0 + 4), tuple(int(c) for c in colours[i]), 1)
        cv2.putText(out, text, (x0, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (245, 245, 245), 1, cv2.LINE_AA)
    return out, legend
