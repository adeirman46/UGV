#!/usr/bin/env python3
"""Does SAM 3.1 load, how fast is it here, and what does it find?

    python3 ugv/tools/semantics/sam3_check.py --camera /dev/video0             # one camera frame
    python3 ugv/tools/semantics/sam3_check.py --camera 0 --from-vlm             # ...labels from the VLM
    python3 ugv/tools/semantics/sam3_check.py                                  # the sample photo
    python3 ugv/tools/semantics/sam3_check.py photo.jpg --labels "dirt trail=0.1" "mud puddle=0.8"

Writes <out>_overlay.png (labelled pixels tinted green -> red by risk) and
<out>_risk.png (the risk image itself, black = 0, white = 1) next to --out.
A camera frame is also kept as <out>.jpg, so you can see what SAM was given.

Labels: --labels (each optionally =risk), else --from-vlm (the VLM's table;
fails if the server is not up), else for a camera frame the VLM's table when
its server answers and the fixed terrain labels when it does not (--no-vlm
skips it), else for the sample its own five.

Times the backbone and each prompt separately, warm, because that split is the
point of the design: the backbone runs once per frame, each extra label costs
only its decode.
"""

from __future__ import annotations

import argparse
import os
import statistics
import sys

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_HERE, "..", "..", "src", "high_level", "perception", "ugv_semantics"))

sys.path.insert(0, _HERE)
from semantics_common import (SAMPLE, camera_name, default_labels, grab_frame,  # noqa: E402
                              parse_labels, save_rgb, shown)
from ugv_semantics.risk_image import compose_risk, overlay  # noqa: E402
from ugv_semantics.terrain_schema import Region  # noqa: E402

DEFAULT = [("gravel path", 0.05, True), ("tall grass", 0.6, False), ("rock", 0.8, False),
           ("mountain", 1.0, False), ("sky", 1.0, False)]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("image", nargs="?", default=SAMPLE)
    ap.add_argument("--camera", default="", help="take one frame from this camera instead of an image")
    ap.add_argument("--labels", nargs="*", help="text prompts, each optionally =risk (default 0.5)")
    ap.add_argument("--from-vlm", action="store_true", help="ask the VLM server for labels and risks")
    ap.add_argument("--no-vlm", action="store_true", help="camera frame: the fixed labels, not the VLM's")
    ap.add_argument("--context", default="", help="mission context for the VLM")
    ap.add_argument("--base-url", default="http://127.0.0.1:8000/v1")
    ap.add_argument("--version", default="sam3.1", choices=("sam3.1", "sam3"))
    ap.add_argument("--checkpoint", default="")
    ap.add_argument("--confidence", type=float, default=0.4)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--repeat", type=int, default=5)
    ap.add_argument("--out", default="/tmp/sam3_check")
    args = ap.parse_args()

    from PIL import Image
    if args.camera:
        try:
            rgb = grab_frame(args.camera)
        except RuntimeError as e:
            print(f"camera: {e}")
            return 2
        source = camera_name(args.camera)
        print(f"camera frame {rgb.shape[1]}x{rgb.shape[0]} -> {save_rgb(rgb, args.out + '.jpg')}")
    else:
        rgb = np.asarray(Image.open(args.image).convert("RGB"))
        source = os.path.basename(args.image)
    if rgb.shape[1] > args.width:
        h = round(rgb.shape[0] * args.width / rgb.shape[1])
        rgb = np.asarray(Image.fromarray(rgb).resize((args.width, h), Image.BILINEAR))

    regions = None
    if args.labels:
        regions = parse_labels(args.labels)
    elif args.from_vlm or (args.camera and not args.no_vlm):
        from ugv_semantics.vlm_client import OpenAICompatClient
        client = OpenAICompatClient(base_url=args.base_url, timeout_s=60.0, image_max_side=args.width)
        if not client.models():
            if args.from_vlm:
                print(f"no VLM server at {args.base_url}. Start it: ./scripts/run/module/vlm.sh")
                return 2
            print("no VLM server: the fixed terrain labels (./scripts/run/module/vlm.sh starts it)")
        else:
            r = client.assess(rgb, args.context)
            if not r.ok:
                print(f"VLM failed: {r.error}")
                return 2
            regions = r.assessment.regions
            print(f"VLM ({r.latency_s:.1f} s): {r.assessment.scene!r}  notes: {r.assessment.notes!r}")
    if regions is None:
        regions = default_labels() if args.camera else [Region(*d) for d in DEFAULT]

    from ugv_semantics.sam3_segmenter import Sam3Segmenter
    seg = Sam3Segmenter(version=args.version, checkpoint=args.checkpoint, confidence=args.confidence)
    labels = [r.label for r in regions]
    backbone, prompts, res = [], [], None
    for i in range(args.repeat):
        res = seg.segment(rgb, labels)
        if i:  # the first call pays for CUDA init and kernel selection
            backbone.append(res.backbone_ms)
            prompts.append(res.prompts_ms)

    h, w = rgb.shape[:2]
    print(f"\n{source} at {w}x{h}, SAM {seg.version}")
    for reg in regions:
        frac = 100.0 * res.masks[reg.label].mean()
        print(f"  {reg.label:20s} risk {reg.risk:4.2f}  {res.instances[reg.label]:3d} instances  "
              f"best {res.scores[reg.label]:4.2f}  {frac:5.1f}% of pixels  "
              f"{res.timings_ms[reg.label]:5.1f} ms")
    if backbone:
        bb, pr = statistics.median(backbone), statistics.median(prompts)
        print(f"\nwarm, median of {len(backbone)}: backbone {bb:.1f} ms + {len(labels)} prompts "
              f"{pr:.1f} ms ({pr / max(1, len(labels)):.1f} ms each) = {bb + pr:.1f} ms "
              f"-> {1000.0 / (bb + pr):.1f} Hz")

    risk, pref, owner = compose_risk((h, w), res.masks, regions)
    Image.fromarray(overlay(rgb, risk, owner)).save(args.out + "_overlay.png")
    Image.fromarray((risk * 255).astype(np.uint8)).save(args.out + "_risk.png")
    out = shown(args.out)
    print(f"\nwrote {out}_overlay.png and {out}_risk.png")
    covered = (owner >= 0).mean() * 100.0
    print(f"{covered:.0f}% of pixels labelled; the rest carry the 0.5 prior")
    return 0


if __name__ == "__main__":
    sys.exit(main())
