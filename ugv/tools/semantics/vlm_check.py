#!/usr/bin/env python3
"""Does the VLM answer, how fast, and is the answer a usable terrain table?

    python3 ugv/tools/semantics/vlm_check.py --camera /dev/video0     # one camera frame, vLLM server
    python3 ugv/tools/semantics/vlm_check.py                         # the sample photo
    python3 ugv/tools/semantics/vlm_check.py photo.jpg --repeat 5
    python3 ugv/tools/semantics/vlm_check.py --backend transformers --model-id Qwen/Qwen3-VL-2B-Instruct

Uses ugv_semantics' own client, prompt and parser — exactly what vlm_node.py
sends — so a pass here means the node will get tables. No ROS needed.

Exit status 0 only if every answer parsed into a table.
"""

from __future__ import annotations

import argparse
import json
import os
import statistics
import sys

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _HERE)
from semantics_common import REPO, SAMPLE, camera_name, grab_frame, save_rgb  # noqa: E402
from ugv_semantics.vlm_client import OpenAICompatClient, TransformersClient  # noqa: E402


def load_rgb(path: str) -> np.ndarray:
    from PIL import Image
    return np.asarray(Image.open(path).convert("RGB"))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("images", nargs="*")
    ap.add_argument("--camera", default="", help="ask about one frame from this camera")
    ap.add_argument("--backend", choices=("openai", "transformers"), default="openai")
    ap.add_argument("--base-url", default="http://127.0.0.1:8000/v1")
    ap.add_argument("--served-model", default="ugv-vlm")
    ap.add_argument("--model-id", default="nvidia/Cosmos-Reason2-8B", help="transformers backend")
    ap.add_argument("--no-schema", action="store_true", help="do not enforce the JSON schema (openai)")
    ap.add_argument("--repeat", type=int, default=3)
    ap.add_argument("--context", default="")
    ap.add_argument("--width", type=int, default=640)
    args = ap.parse_args()

    if args.backend == "openai":
        client = OpenAICompatClient(base_url=args.base_url, model=args.served_model,
                                    enforce_schema=not args.no_schema, image_max_side=args.width)
        served = client.models()
        if not served:
            print(f"no VLM server at {args.base_url}. Start it: ./scripts/run/module/vlm.sh")
            return 2
        print(f"server {args.base_url} serves {served}")
    else:
        client = TransformersClient(model_id=args.model_id, image_max_side=args.width)
        print(f"loading {args.model_id} in-process (first call includes the load)")

    inputs = []                         # (name, rgb)
    if args.camera:
        try:
            rgb = grab_frame(args.camera)
            kept = save_rgb(rgb, os.path.join(REPO, "outputs", "vlm", "camera.jpg"))
            inputs.append((f"{camera_name(args.camera)} (the frame: {kept})", rgb))
        except RuntimeError as e:
            print(f"camera: {e}\n        the sample photo instead")
    for path in args.images or ([] if inputs else [SAMPLE]):
        inputs.append((os.path.basename(path), load_rgb(path)))

    ok_all, lat = True, []
    for name, rgb in inputs:
        print(f"\n── {name}  {rgb.shape[1]}x{rgb.shape[0]}")
        for i in range(args.repeat):
            r = client.assess(rgb, args.context)
            tag = "warm" if i else "first"
            if not r.ok:
                ok_all = False
                print(f"  [{tag}] {r.latency_s:5.2f} s  FAILED: {r.error}")
                if r.raw:
                    print("  raw: " + r.raw[:500].replace("\n", " "))
                continue
            if i:
                lat.append(r.latency_s)
            a = r.assessment
            print(f"  [{tag}] {r.latency_s:5.2f} s  scene={a.scene!r}")
            if i == 0:
                for reg in a.regions:
                    print(f"      {reg.risk:4.2f} {'*' if reg.preferred else ' '} {reg.label}")
                print(f"      notes: {a.notes}")
                print("      json: " + json.dumps(json.loads(a.to_json())))
    if lat:
        print(f"\nwarm latency: median {statistics.median(lat):.2f} s, "
              f"max {max(lat):.2f} s over {len(lat)} calls")
    print("RESULT: " + ("every answer parsed" if ok_all else "SOME ANSWERS FAILED"))
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
