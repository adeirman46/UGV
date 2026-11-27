"""When is a frame worth a VLM query? Only when the scene has changed.

A VLM answer costs seconds of GPU; a camera delivers 15 frames a second of
mostly the same trail. CATNAV cut VLM calls by 85.7% by asking only on scene
change, and the plan adopts that. This is the cheap version of their test:

    embedding  = a 32 x 24 colour thumbnail (exact area means), mean-removed
                 and unit-norm, so global brightness changes do not count
    distance   = 1 - cosine similarity to the last frame that WAS queried

Comparing against the last QUERIED frame, not the previous frame, matters: a
slow pan changes little frame to frame and a lot in total, and comparing
neighbours would never fire.

Two clocks bound it from both sides:
    min_period_s  never ask faster than this, however novel (the GPU is shared)
    max_period_s  ask at least this often anyway (a table can be wrong, and
                  waiting forever for a big enough change keeps it wrong)

Swap embed() for a CLIP/RADIO feature when the thumbnail proves too coarse; the
gate logic does not change. No ROS, numpy only.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np


def area_thumbnail(rgb: np.ndarray, width: int = 32, height: int = 24) -> np.ndarray:
    """Exact area-mean downsample, float32, no cv2 needed."""
    img = rgb.astype(np.float32)
    h, w = img.shape[:2]
    ys = np.linspace(0, h, height + 1).astype(int)
    xs = np.linspace(0, w, width + 1).astype(int)
    rows = np.add.reduceat(img, ys[:-1], axis=0) / np.diff(ys)[:, None, None]
    return np.add.reduceat(rows, xs[:-1], axis=1) / np.diff(xs)[None, :, None]


def embed(rgb: np.ndarray) -> np.ndarray:
    v = area_thumbnail(rgb).ravel()
    v = v - v.mean()
    n = np.linalg.norm(v)
    return v / n if n > 1e-6 else v


@dataclass
class NoveltyGate:
    threshold: float = 0.12
    min_period_s: float = 1.0
    max_period_s: float = 15.0

    _last_emb: Optional[np.ndarray] = None
    _last_t: float = -1e9

    def check(self, rgb: np.ndarray, now: float) -> Tuple[bool, str, float, np.ndarray]:
        """(should_query, reason, distance, embedding). Does not change state."""
        emb = embed(rgb)
        if self._last_emb is None:
            return True, "first frame", 1.0, emb
        dist = float(1.0 - np.dot(emb, self._last_emb))
        dt = now - self._last_t
        if dt < self.min_period_s:
            return False, "too soon", dist, emb
        if dt >= self.max_period_s:
            return True, "refresh", dist, emb
        if dist > self.threshold:
            return True, "scene changed", dist, emb
        return False, "same scene", dist, emb

    def mark(self, emb: np.ndarray, now: float) -> None:
        """Record that THIS frame was sent to the VLM."""
        self._last_emb, self._last_t = emb, now
