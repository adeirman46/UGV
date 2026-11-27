"""SAM 3 / SAM 3.1: segment every instance of each label, one backbone pass per frame.

    seg = Sam3Segmenter(version="sam3.1")
    result = seg.segment(rgb, ["dirt trail", "mud puddle", "fallen log"])
    result.masks["mud puddle"]      # HxW bool, union of every puddle found

The expensive part of SAM 3 is the image backbone; a text prompt only runs the
text encoder and the grounding head against features already computed. So the
backbone runs ONCE per frame (Sam3Processor.set_image) and each label is
decoded against those shared features — the DART approach the plan cites, and
why the cost grows slowly with the number of labels. Text features are cached
per label too: the VLM's labels repeat from frame to frame.

SAM 3 vs 3.1: 3.1 (March 2026) adds Object Multiplex to the VIDEO tracker. Its
detector weights load into this image model; the only tensors it lacks belong
to the one pyramid level the image model discards (see _load_detector). Every
load is checked — the detector tensors the checkpoint did NOT provide are
counted — and an incomplete one is refused in favour of the SAM 3 checkpoint,
never run with random weights.

On the DGX Spark, one convolution must run in fp32: cuDNN's bf16 kernel for the
patch embedding is wrong on the GB10 (see _patch_embed_in_fp32).

Needs the gated checkpoints: accept the licence at huggingface.co/facebook/sam3.1
(and facebook/sam3), then `hf auth login`.
"""

from __future__ import annotations

import contextlib
import time
import warnings
from collections import OrderedDict
from dataclasses import dataclass, field
from typing import Callable, Dict, List

import numpy as np

# Importing sam3 prints three deprecation warnings that are about its OWN code
# (its pkg_resources import, its torch.jit.script call, its timm import path),
# not ours, and change nothing at run time. In yellow on every start they read
# like a failure. Silenced by exact message, so any other warning still shows.
for _msg, _cat in (("pkg_resources is deprecated", UserWarning),
                   (r"`torch\.jit\.script` is deprecated", FutureWarning),
                   (r"Importing from timm\.models\.layers is deprecated", FutureWarning)):
    warnings.filterwarnings("ignore", message=_msg, category=_cat)


@dataclass
class SegResult:
    masks: Dict[str, np.ndarray]                    # label -> HxW bool
    scores: Dict[str, float]                        # label -> best instance score
    instances: Dict[str, int]                       # label -> instances found
    backbone_ms: float = 0.0
    prompts_ms: float = 0.0
    timings_ms: Dict[str, float] = field(default_factory=dict)


class Sam3Segmenter:
    def __init__(self, version: str = "sam3.1", checkpoint: str = "", device: str = "cuda",
                 confidence: float = 0.4, dtype: str = "bfloat16", text_cache_size: int = 64,
                 batch_prompts: bool = True, compile: bool = False,
                 log: Callable[[str], None] = print) -> None:
        import torch
        from sam3.model.sam3_image_processor import Sam3Processor
        from sam3.model_builder import build_sam3_image_model

        self._torch = torch
        self.device = device
        self.log = log
        self.autocast_dtype = getattr(torch, dtype) if dtype and dtype != "float32" else None

        t0 = time.monotonic()
        model = build_sam3_image_model(device=device, load_from_HF=False, checkpoint_path=None,
                                       compile=compile)
        self.checkpoint, self.version = self._load_weights(model, version, checkpoint)
        self._patch_embed_in_fp32(model)
        self.model = model.eval()
        # 1008x1008 is the only input size the model supports: its position
        # encodings are built for it, and 840 fails an internal assert.
        # Measured on the GB10 (2026-11-26), SAM 3.1, 640 px frame:
        #   backbone 175-185 ms, then ~37 ms per label   -> 8 labels 2.0 Hz, 3 labels 3.4 Hz
        #   batch_prompts (one pass for all labels)       -> ~5% faster
        #   compile=True (+40 s at startup)               -> backbone 155 ms; 3 labels 3.6 Hz
        # Real-time semantics is a distilled segmenter's job; see docs/semantic_navigation.md.
        self.processor = Sam3Processor(model, device=device, confidence_threshold=confidence)
        self.confidence = confidence
        self.batch_prompts = batch_prompts
        self._text_cache: "OrderedDict[str, dict]" = OrderedDict()
        self._text_cache_size = text_cache_size
        # The fast path reaches two private methods of the processor. If a
        # future sam3 renames them, fall back to the public call (slower: it
        # re-encodes the text every frame) instead of breaking.
        self._fast = hasattr(self.processor, "_forward_grounding") and \
            hasattr(self.model, "_get_dummy_prompt")
        self.log(f"SAM {self.version} ready on {device} in {time.monotonic() - t0:.1f} s "
                 f"({self.checkpoint})")

    # ── weights ─────────────────────────────────────────────────────────────

    def _load_weights(self, model, version: str, checkpoint: str):
        from sam3.model_builder import download_ckpt_from_hf
        attempts = [(version, checkpoint)] if checkpoint else [(version, "")]
        if version == "sam3.1" and not checkpoint:
            attempts.append(("sam3", ""))
        last_err = None
        for ver, path in attempts:
            try:
                path = path or download_ckpt_from_hf(version=ver)
                missing = self._load_detector(model, path)
            except Exception as exc:  # gated, offline, corrupt
                last_err = exc
                self.log(f"SAM {ver}: could not load ({exc})")
                continue
            if not missing:
                return path, ver
            self.log(f"SAM {ver}: {len(missing)} detector tensors missing from {path} "
                     f"(first: {missing[:3]}) — not using it")
            last_err = RuntimeError(f"{len(missing)} missing keys")
        raise RuntimeError(f"no usable SAM 3 checkpoint: {last_err}. Accept the licence at "
                           "huggingface.co/facebook/sam3.1 and facebook/sam3, then `hf auth login`.")

    def _load_detector(self, model, path: str) -> List[str]:
        """The same key mapping as sam3.model_builder._load_checkpoint, but it
        RETURNS what is missing instead of printing it."""
        torch = self._torch
        ckpt = torch.load(path, map_location="cpu", weights_only=True)
        if isinstance(ckpt, dict) and isinstance(ckpt.get("model"), dict):
            ckpt = ckpt["model"]
        state = {k.replace("detector.", "", 1): v for k, v in ckpt.items() if "detector" in k}
        missing, _unexpected = model.load_state_dict(state, strict=False)
        # The instance-interactivity predictor is not built here; its keys are
        # not ours to miss.
        missing = [k for k in missing if not k.startswith("inst_interactive_predictor")]
        # Neither are pyramid levels the backbone DISCARDS. The image model
        # builds a four-level neck (scales 4, 2, 1, 0.5) and drops the last level
        # (`scalp=1`) before anything reads it. SAM 3.1's detector has a
        # three-level neck — exactly the levels that are used — so its checkpoint
        # lacks only the discarded level's conv (backbone.vision_backbone.convs.3).
        # Read from the model rather than assumed, so a future sam3 that uses
        # that level makes these keys count as missing again. Every OTHER missing
        # tensor still disqualifies the checkpoint.
        discarded = self._discarded_level_prefixes(model)
        return [k for k in missing if not k.startswith(discarded)] if discarded else missing

    @staticmethod
    def _discarded_level_prefixes(model) -> tuple:
        backbone = getattr(model, "backbone", None)
        scalp = int(getattr(backbone, "scalp", 0) or 0)
        convs = getattr(getattr(backbone, "vision_backbone", None), "convs", None)
        if scalp <= 0 or convs is None:
            return ()
        n = len(convs)
        return tuple(f"backbone.vision_backbone.convs.{i}." for i in range(max(0, n - scalp), n))

    def _patch_embed_in_fp32(self, model) -> None:
        """Run the ViT's patch-embedding convolution in fp32, whatever autocast says.

        cuDNN 9.28 on the DGX Spark's GB10 (sm_121) computes THIS convolution —
        3 -> 1024 channels, 14x14 kernel, stride 14 — wrongly in bf16: relative
        error 1.50 against the CPU, i.e. noise. fp32 cuDNN is right (5e-4), and so
        is bf16 with cuDNN off. Every layer after it then works on noise, and SAM
        "finds" a regular grid of blobs instead of the truck in front of it —
        with any checkpoint, through sam3's own README code path too. Measured
        2026-11-26; see docs/semantic_navigation.md. With 3 input channels the
        fp32 conv costs next to nothing, so it is done unconditionally.
        """
        torch = self._torch
        trunk = model.backbone.vision_backbone.trunk
        for conv in [m for m in trunk.patch_embed.modules() if isinstance(m, torch.nn.Conv2d)]:
            original = conv.forward

            def forward(x, _original=original, _conv=conv):
                with torch.autocast(device_type=x.device.type, enabled=False):
                    return _original(x.float())

            conv.forward = forward

    # ── inference ───────────────────────────────────────────────────────────

    def _text(self, label: str) -> dict:
        feats = self._text_cache.get(label)
        if feats is None:
            feats = self.model.backbone.forward_text([label], device=self.device)
            self._text_cache[label] = feats
            if len(self._text_cache) > self._text_cache_size:
                self._text_cache.popitem(last=False)
        else:
            self._text_cache.move_to_end(label)
        return feats

    def _prompt(self, state: dict, label: str) -> dict:
        if not self._fast:
            return self.processor.set_text_prompt(prompt=label, state=state)
        state["backbone_out"].update(self._text(label))
        if "geometric_prompt" not in state:
            state["geometric_prompt"] = self.model._get_dummy_prompt()
        return self.processor._forward_grounding(state)

    def _text_batch(self, labels: tuple) -> dict:
        feats = self._text_cache.get(labels)
        if feats is None:
            feats = self.model.backbone.forward_text(list(labels), device=self.device)
            self._text_cache[labels] = feats
            if len(self._text_cache) > self._text_cache_size:
                self._text_cache.popitem(last=False)
        else:
            self._text_cache.move_to_end(labels)
        return feats

    def _ground_all(self, state: dict, labels: List[str], h: int, w: int, out: SegResult) -> None:
        """Every label in ONE pass of the fusion encoder and decoder.

        Prompt by prompt, each label is its own small batch and the GPU idles
        between them: 8 labels cost 8 x ~38 ms. SAM 3's grounding already takes
        a batch — N queries, each naming an image (all 0: the same frame) and a
        text — so they go through together. Masks are reduced to one per label
        at the decoder's own resolution (max over kept instances, in logits) and
        upsampled ONCE, not instance by instance.
        """
        from sam3.model.data_misc import FindStage
        torch = self._torch
        n = len(labels)
        state["backbone_out"].update(self._text_batch(tuple(labels)))
        find = FindStage(
            img_ids=torch.zeros(n, device=self.device, dtype=torch.long),
            text_ids=torch.arange(n, device=self.device, dtype=torch.long),
            input_boxes=None, input_boxes_mask=None, input_boxes_label=None,
            input_points=None, input_points_mask=None)
        res = self.model.forward_grounding(
            backbone_out=state["backbone_out"], find_input=find,
            geometric_prompt=self.model._get_dummy_prompt(num_prompts=n), find_target=None)
        # Scores exactly as Sam3Processor computes them: query x presence.
        probs = (res["pred_logits"].sigmoid() *
                 res["presence_logit_dec"].sigmoid().unsqueeze(1)).squeeze(-1)     # N x Q
        keep = probs > self.confidence
        logits = res["pred_masks"]                                                 # N x Q x h' x w'
        union = torch.where(keep[..., None, None], logits,
                            torch.full_like(logits, -1e4)).amax(dim=1)             # N x h' x w'
        masks = torch.nn.functional.interpolate(
            union[:, None].float(), size=(h, w), mode="bilinear", align_corners=False)[:, 0] > 0
        masks = masks.cpu().numpy()
        best = torch.where(keep, probs, torch.zeros_like(probs)).amax(dim=1).float().cpu().numpy()
        counts = keep.sum(dim=1).cpu().numpy()
        for i, label in enumerate(labels):
            out.masks[label] = masks[i]
            out.scores[label] = float(best[i])
            out.instances[label] = int(counts[i])

    def segment(self, rgb: np.ndarray, labels: List[str]) -> SegResult:
        """rgb: HxWx3 uint8. Masks come back at the same HxW.

        Feed a downscaled frame (640 px wide is plenty): the model sees 1008x1008
        whatever arrives, but every mask is upsampled to the INPUT size, and a
        1920x1200 mask per instance per label is memory traffic for nothing.
        """
        torch = self._torch
        h, w = rgb.shape[:2]
        out = SegResult(masks={}, scores={}, instances={})
        ctx = torch.autocast("cuda", dtype=self.autocast_dtype) \
            if self.autocast_dtype is not None and self.device.startswith("cuda") \
            else contextlib.nullcontext()
        with torch.inference_mode(), ctx:
            t0 = time.monotonic()
            # A CHW uint8 TENSOR, not an HWC ndarray: set_image reads the size
            # as shape[-2:], which for HWC is (W, 3).
            image = torch.from_numpy(np.array(rgb, copy=True)).to(self.device).permute(2, 0, 1)
            state = self.processor.set_image(image)
            self._sync()
            t1 = time.monotonic()
            out.backbone_ms = (t1 - t0) * 1e3
            if labels and self.batch_prompts and self._fast:
                self._ground_all(state, list(labels), h, w, out)
                self._sync()
                out.prompts_ms = (time.monotonic() - t1) * 1e3
                for label in labels:
                    out.timings_ms[label] = out.prompts_ms / len(labels)
                return out
            for label in labels:
                tl = time.monotonic()
                state = self._prompt(state, label)
                masks = state["masks"]                       # N x 1 x H x W bool
                scores = state["scores"]
                if masks.shape[0]:
                    out.masks[label] = masks.any(dim=0)[0].cpu().numpy()
                    out.scores[label] = float(scores.max())
                else:
                    out.masks[label] = np.zeros((h, w), dtype=bool)
                    out.scores[label] = 0.0
                out.instances[label] = int(masks.shape[0])
                out.timings_ms[label] = (time.monotonic() - tl) * 1e3
            out.prompts_ms = (time.monotonic() - t1) * 1e3
        return out

    def _sync(self) -> None:
        if self.device.startswith("cuda"):
            self._torch.cuda.synchronize()

