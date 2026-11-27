"""The semantic loop's logic, without a GPU, a model or ROS.

    python3 -m pytest ugv/src/high_level/perception/ugv_semantics/test -q
    python3 ugv/src/high_level/perception/ugv_semantics/test/test_semantics.py

Pins the three things that are wrong silently when they are wrong: an answer
that should be rejected getting through, overlapping masks resolving to the
LESS careful risk, and the novelty gate firing on nothing (or never).
"""

import os
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ugv_semantics.image_utils import image_msg_to_rgb  # noqa: E402
from ugv_semantics.novelty import NoveltyGate, area_thumbnail  # noqa: E402
from ugv_semantics.risk_image import compose_risk  # noqa: E402
from ugv_semantics.terrain_schema import (Region, normalize_label,  # noqa: E402
                                          parse_assessment, system_prompt)


# ── parsing ──────────────────────────────────────────────────────────────────

GOOD = ('{"scene": "forest trail, wet", "regions": ['
        '{"label": "Dirt trail", "risk": 0.1, "preferred": true},'
        '{"label": "mud puddle", "risk": 0.8, "preferred": false}],'
        '"notes": "stay on trail"}')


def test_parses_a_clean_answer():
    a = parse_assessment(GOOD)
    assert a.scene == "forest trail, wet"
    assert [r.label for r in a.regions] == ["dirt trail", "mud puddle"]
    assert a.regions[0].preferred and not a.regions[1].preferred


def test_survives_reasoning_and_fences():
    text = "<think>The trail is in the centre...</think>\nHere you go:\n```json\n" + GOOD + "\n```"
    assert len(parse_assessment(text).regions) == 2


def test_clamps_risk_and_drops_junk():
    a = parse_assessment('{"scene":"x","notes":"","regions":['
                         '{"label":"cliff","risk":7,"preferred":false},'
                         '{"label":"","risk":0.2,"preferred":true},'
                         '{"label":"grass","risk":"high","preferred":false},'
                         '{"label":"road","risk":-1,"preferred":true}]}')
    by = {r.label: r for r in a.regions}
    assert set(by) == {"cliff", "road"}
    assert by["cliff"].risk == 1.0 and by["road"].risk == 0.0


def test_duplicate_label_keeps_the_cautious_risk():
    a = parse_assessment('{"scene":"","notes":"","regions":['
                         '{"label":"grass","risk":0.2,"preferred":true},'
                         '{"label":"Grass ","risk":0.7,"preferred":false}]}')
    assert len(a.regions) == 1 and a.regions[0].risk == 0.7 and not a.regions[0].preferred


def test_rejects_answers_without_a_table():
    for bad in ("no json here", '{"scene": "x"}', '{"regions": []}', "[1, 2]",
                '{"regions": [{"label": "x"}]}'):
        try:
            parse_assessment(bad)
        except ValueError:
            continue
        raise AssertionError(f"accepted {bad!r}")


def test_labels_are_noun_phrases_for_sam():
    assert normalize_label("  Fallen   LOG. ") == "fallen log"
    assert len(normalize_label("x" * 100)) <= 40
    assert "noun phrase" in system_prompt()


# ── risk composition ─────────────────────────────────────────────────────────

def test_overlap_takes_the_higher_risk_and_unlabelled_gets_the_prior():
    h, w = 4, 6
    trail = np.zeros((h, w), bool); trail[:, :4] = True
    mud = np.zeros((h, w), bool); mud[:, 2:5] = True
    regions = [Region("dirt trail", 0.1, True), Region("mud puddle", 0.8, False)]
    risk, pref, owner = compose_risk((h, w), {"dirt trail": trail, "mud puddle": mud}, regions, 0.5)
    assert np.allclose(risk[:, :2], 0.1)          # trail only
    assert np.allclose(risk[:, 2:5], 0.8)         # overlap -> the mud wins
    assert np.allclose(risk[:, 5], 0.5)           # nothing -> prior
    assert (pref[:, :2] == 255).all() and (pref[:, 2:] == 0).all()
    assert (owner[:, 5] == -1).all()


def test_order_of_regions_does_not_matter():
    m1 = np.eye(5, dtype=bool); m2 = np.ones((5, 5), bool)
    a = [Region("a", 0.9, False), Region("b", 0.2, True)]
    r1, _, _ = compose_risk((5, 5), {"a": m1, "b": m2}, a)
    r2, _, _ = compose_risk((5, 5), {"a": m1, "b": m2}, a[::-1])
    assert np.array_equal(r1, r2)


# ── novelty ──────────────────────────────────────────────────────────────────

def _scene(seed):
    rng = np.random.default_rng(seed)
    base = rng.integers(0, 255, (24, 32, 3)).astype(np.uint8)
    return np.kron(base, np.ones((20, 20, 1), np.uint8))        # 480 x 640


def test_thumbnail_is_an_exact_area_mean():
    img = np.zeros((48, 64, 3), np.uint8); img[:24] = 200
    t = area_thumbnail(img, 32, 24)
    assert np.allclose(t[:12], 200) and np.allclose(t[12:], 0)


def test_gate_first_same_new_and_clocks():
    g = NoveltyGate(threshold=0.12, min_period_s=1.0, max_period_s=15.0)
    a, b = _scene(1), _scene(2)
    ask, why, _, emb = g.check(a, 0.0)
    assert ask and why == "first frame"
    g.mark(emb, 0.0)
    brighter = np.clip(a.astype(int) + 30, 0, 255).astype(np.uint8)
    assert not g.check(brighter, 5.0)[0]                    # exposure change is not a new scene
    assert not g.check(b, 0.5)[0]                           # new, but too soon
    assert g.check(b, 2.0)[1] == "scene changed"
    assert g.check(a, 16.0)[1] == "refresh"                 # same scene, but too long ago


# ── image decoding ───────────────────────────────────────────────────────────

def _msg(enc, h, w, data, step):
    return SimpleNamespace(encoding=enc, height=h, width=w, step=step, data=bytes(data))


def test_bgr_with_row_padding():
    h, w = 2, 3
    rows = []
    for y in range(h):
        row = []
        for x in range(w):
            row += [10, 20, 30]                              # B G R
        rows += row + [0, 0]                                 # 2 bytes of padding
    rgb = image_msg_to_rgb(_msg("bgr8", h, w, rows, w * 3 + 2))
    assert rgb.shape == (2, 3, 3) and (rgb[..., 0] == 30).all() and (rgb[..., 2] == 10).all()


def test_yuyv_grey():
    # Y=126 (limited range mid-grey), U=V=128 -> R=G=B
    data = [126, 128, 126, 128] * 2
    rgb = image_msg_to_rgb(_msg("yuyv", 1, 4, data, 8))
    assert rgb.shape == (1, 4, 3)
    assert np.ptp(rgb) <= 1 and abs(int(rgb[0, 0, 0]) - 128) <= 2


if __name__ == "__main__":
    failed = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"  ok    {name}")
            except Exception as exc:  # noqa: BLE001
                failed += 1
                print(f"  FAIL  {name}: {type(exc).__name__} {exc}")
    sys.exit(1 if failed else 0)
