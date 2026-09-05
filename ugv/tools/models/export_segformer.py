#!/usr/bin/env python3
"""SegFormer-B0 from HuggingFace -> ONNX, at the size the vehicle runs.

    export_segformer.py OUT.onnx [--width 640] [--height 360] [--model ID]

Node 4's model. The default checkpoint is `nvidia/segformer-b0-finetuned-ade-512-512`,
which already knows road, sidewalk, grass, tree, person, car — the classes that
decide whether the ground ahead is drivable.

── Why a FIXED input size ──────────────────────────────────────────────────

TensorRT builds an engine for ONE input shape unless you set up optimisation
profiles, and a dynamic-shape engine is slower and much fiddlier to get right.
The camera is fixed at 640x360, so the model is too.

── Why the size is 640x360 and not 512x512 ─────────────────────────────────

The checkpoint was FINETUNED at 512x512, and inference at a different aspect
ratio costs some accuracy. It is taken deliberately: the camera is 16:9, and
letterboxing to square would waste a third of the pixels on grey bars while
making every object smaller. A wide, slightly-off-aspect input beats a square
one that throws away the sides of the road.
"""

import argparse
import sys

import torch
from transformers import SegformerForSemanticSegmentation

DEFAULT_MODEL = "nvidia/segformer-b0-finetuned-ade-512-512"


class Wrapped(torch.nn.Module):
    """CLASS IDS at the input resolution — not logits, and not at 1/4 stride.

    SegFormer's head emits h/4 x w/4. Upsampling belongs here rather than in the
    node, because doing it inside the engine costs nothing on a GPU that is
    already resident and saves the node a resize of a 150-channel tensor.
    """

    def __init__(self, model, height, width):
        super().__init__()
        self.model = model
        self.size = (height, width)

    def forward(self, pixel_values):
        logits = self.model(pixel_values=pixel_values).logits

        # ARGMAX FIRST, THEN UPSAMPLE. The other order interpolates 150 channels
        # up to 640x360 — 34.5 million floats — and only then reduces them. This
        # way the reduction happens on the head's native h/4 x w/4 output, 2.2
        # million values, and what gets resized is ONE channel of ids.
        #
        # It is not an approximation worth worrying about: bilinear on logits
        # followed by argmax and nearest on ids differ only within a pixel of a
        # class boundary, which is inside the model's own accuracy.
        ids = torch.argmax(logits, dim=1, keepdim=True).to(torch.float32)
        up = torch.nn.functional.interpolate(
            ids, size=self.size, mode="nearest")
        # The node gets one channel of class ids. Reducing on the CPU instead
        # cost 185 ms for 150 channels at 640x360 — six times the network — and
        # held the pipeline at 4.4 Hz on a card that infers far faster.
        return up[:, 0].to(torch.int32)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("--model", default=DEFAULT_MODEL)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=360)
    ap.add_argument("--opset", type=int, default=13)
    args = ap.parse_args()

    print(f"   • fetching {args.model}")
    model = SegformerForSemanticSegmentation.from_pretrained(args.model)
    model.eval()

    n_classes = model.config.num_labels
    print(f"   • {n_classes} classes, input {args.width}x{args.height}")

    wrapped = Wrapped(model, args.height, args.width).eval()
    dummy = torch.randn(1, 3, args.height, args.width)

    with torch.no_grad():
        torch.onnx.export(
            wrapped, dummy, args.out,
            input_names=["pixel_values"],
            output_names=["classes"],
            opset_version=args.opset,
            do_constant_folding=True,
            # NO dynamic axes. See the note at the top: a fixed shape is what
            # lets TensorRT build one fast engine instead of a profile.
        )
    print(f"   ✓ {args.out}")

    # The class names, next to the model. A class id is not a decision; the node
    # needs to know which ids are drivable, and that list is checkpoint-specific.
    labels = getattr(model.config, "id2label", {})
    if labels:
        names = args.out.rsplit(".", 1)[0] + ".labels.txt"
        with open(names, "w") as f:
            for i in sorted(labels, key=int):
                f.write(f"{i}\t{labels[i]}\n")
        print(f"   ✓ {names}   ({len(labels)} names)")

        # Which ids are ground you can drive on. Named rather than numbered
        # because ADE20K's numbering differs between checkpoints, and a hard
        # coded list of integers is wrong the first time anyone changes model.
        drivable = {"road", "sidewalk", "pavement", "earth", "ground", "path",
                    "field", "grass", "sand", "dirt track", "land", "runway",
                    "floor"}
        ids = sorted(int(i) for i, n in labels.items()
                     if any(d == part.strip() for part in n.split(",")
                            for d in drivable))
        print(f"   • traversable_classes: {ids}")
        print("     put that in ugv_segmentation/config/segmentation.yaml")
    return 0


if __name__ == "__main__":
    sys.exit(main())
