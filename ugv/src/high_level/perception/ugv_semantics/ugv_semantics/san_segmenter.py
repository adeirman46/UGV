"""SAN behind Sam3Segmenter's interface: the open-vocabulary segmenter ROAM uses (leggedrobotics/roam,
vlm_nav/models/san_models.py): CLIP ViT-B/16 with a side adapter network, Mendel192/san san_vit_b_16.pth.

    seg = SanSegmenter()
    result = seg.segment(rgb, ["dirt road", "small puddles", "parked vehicle"])
    result.masks["dirt road"]       # HxW bool

Every pixel gets ONE of the labels (the argmax over the VLM's labels and "other"), so the ground is always
labelled; SAM 3 marks only the instances a phrase matches and leaves the rest unlabelled, and with the VLM's
wording ("weathered concrete surface") it often found no road at all. 2026-12-14, 59 live frames, against the
LiDAR's ground points: SAN called 97 % of them drivable, SAM 3.1 69 %; SAN 142 ms a frame, SAM 3.1 ~1 s.

Installed outside the image, so the image stays as it is (outputs/san/build.sh): detectron2, SAN (git
mktk1117/SAN, editable) and open_clip_torch 2.16.0 (SAN needs that one) under pythonpath; the weights and
CLIP's in the Hugging Face cache.
"""

from __future__ import annotations

import glob
import os
import site
import time
from typing import Callable, List

import numpy as np

from ugv_semantics.sam3_segmenter import SegResult

DEFAULT_PYTHONPATH = "/workspace/outputs/san/pyuser/lib/python3.12/site-packages"
DEFAULT_CONFIG = "/workspace/outputs/san/SAN/configs/san_clip_vit_res4_coco.yaml"


def _hf_weights(name: str = "san_vit_b_16.pth") -> str:
    home = os.environ.get("HF_HOME", os.path.expanduser("~/.cache/huggingface"))
    found = sorted(glob.glob(os.path.join(home, "hub", "models--Mendel192--san", "snapshots", "*", name)))
    if not found:
        raise FileNotFoundError(f"{name} not in {home}/hub (python3 ugv/tools/models/hf_fetch.py Mendel192/san {name})")
    return found[-1]


class SanSegmenter:
    def __init__(self, pythonpath: str = DEFAULT_PYTHONPATH, config: str = DEFAULT_CONFIG, weights: str = "",
                 device: str = "cuda",
                 extra: List[str] = ("sky", "tree", "building", "fence", "water", "person", "car", "truck",
                                     "pole", "wall", "rock", "other"),
                 short_side: int = 640,
                 log: Callable[[str], None] = print) -> None:
        t0 = time.monotonic()
        if pythonpath and os.path.isdir(pythonpath):
            site.addsitedir(pythonpath)               # .pth files too: SAN is installed editable there
        import torch
        from detectron2.checkpoint import DetectionCheckpointer
        from detectron2.config import get_cfg
        from detectron2.engine import DefaultTrainer
        from detectron2.projects.deeplab import add_deeplab_config
        from san import add_san_config

        cfg = get_cfg()
        add_deeplab_config(cfg)
        add_san_config(cfg)
        cfg.merge_from_file(config)
        # No CLIP download: SAN's checkpoint holds the whole model, CLIP included (its own "openai" weights were
        # fetched from the internet into a cache the stack's container does not keep, and the vehicle is offline).
        cfg.MODEL.SAN.CLIP_PRETRAINED_NAME = ""
        cfg.MODEL.DEVICE = device
        cfg.freeze()
        self._torch = torch
        self.model = DefaultTrainer.build_model(cfg)
        path = weights or _hf_weights()
        DetectionCheckpointer(self.model).resume_or_load(path)
        self.model.eval()
        if device.startswith("cuda"):
            self.model = self.model.cuda()
        # Always offered besides the VLM's labels, never given a risk (unlabelled: the prior): SAN puts every pixel
        # in SOME label, and without these a person or a rock the VLM did not name could land in "road".
        self.extra = [e for e in extra if e]
        self.short_side = short_side
        self.version = "SAN ViT-B/16"
        log(f"SAN ready on {device} in {time.monotonic() - t0:.1f} s ({os.path.basename(path)})")

    def segment(self, rgb: np.ndarray, labels: List[str]) -> SegResult:
        """rgb: HxWx3 uint8; masks at the same HxW, one label per pixel (the extras', e.g. "other", left out)."""
        import cv2
        torch = self._torch
        h, w = rgb.shape[:2]
        keys, vocab = [], []
        for lab in labels:                            # the VLM's own strings are the keys; SAN gets them lowercased
            v = lab.lower().strip()
            if v and v not in vocab:
                keys.append(lab)
                vocab.append(v)
        out = SegResult(masks={}, scores={}, instances={})
        if not vocab:
            return out
        # an extra the VLM already names in its own words ("tree" when it says "trees", "road" in "paved road")
        # would split that region between two labels: left out for this frame
        full = vocab + [e for e in self.extra
                        if e not in vocab and not any(e in v or v in e for v in vocab)]
        s = self.short_side / float(min(h, w))
        x = cv2.resize(rgb, (int(round(w * s)), int(round(h * s))), interpolation=cv2.INTER_LINEAR)
        x = torch.from_numpy(np.ascontiguousarray(x)).float().permute(2, 0, 1)
        t0 = time.monotonic()
        with torch.no_grad():
            r = self.model([{"image": x, "height": h, "width": w, "vocabulary": full}])[0]["sem_seg"]
            p = torch.softmax(r.float(), dim=0)
            conf, lab = p.max(dim=0)
        lab, conf = lab.cpu().numpy(), conf.cpu().numpy()
        out.backbone_ms = (time.monotonic() - t0) * 1000.0
        out.label_map, out.vocab, out.n_named = lab, full, len(keys)    # every label, for the label view
        for i, key in enumerate(keys):
            m = lab == i
            out.masks[key] = m
            out.instances[key] = int(m.any())
            out.scores[key] = float(conf[m].mean()) if m.any() else 0.0
        return out
