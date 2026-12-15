"""ugv_semantics.risk_image.label_view: every SAN label in its own colour, its name on it (2026-12-14)."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ugv_semantics.risk_image import label_colour, label_view  # noqa: E402


def test_label_view_colours_by_kind_and_lists_every_label_largest_first():
    vocab = ["concrete road", "trees", "parked military vehicle", "sky", "other"]
    lm = np.zeros((120, 160), int)
    lm[:40] = 3                                  # sky
    lm[40:70] = 1                                # trees
    lm[70:80, 60:100] = 2                        # the vehicle
    rgb = np.full((120, 160, 3), 128, np.uint8)
    out, legend = label_view(rgb, lm, vocab)
    assert out.shape == rgb.shape
    assert [e["label"] for e in legend] == ["concrete road", "sky", "trees", "parked military vehicle"]
    assert label_colour("parked military vehicle")[0] > 200          # a vehicle: red
    assert label_colour("wet asphalt road") == label_colour("concrete road")   # a road is a road, any wording
    assert label_colour("grassy shoulder") != label_colour("trees")
