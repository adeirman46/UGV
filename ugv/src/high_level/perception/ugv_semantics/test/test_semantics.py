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
from ugv_semantics.terrain_schema import (Assessment, LabelMemory, Region, is_solid,  # noqa: E402
                                          normalize_label, parse_assessment, system_prompt)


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


def test_solid_things_are_always_never_drive():
    """What the 8B model answered on 2026-12-10, on a road between trees and buildings."""
    a = parse_assessment('{"scene":"Paved road with trees and buildings","notes":"","regions":['
                         '{"label":"paved road","risk":0.0,"preferred":true},'
                         '{"label":"trees","risk":0.0,"preferred":true},'
                         '{"label":"buildings","risk":0.0,"preferred":true},'
                         '{"label":"parked military vehicle","risk":0.3,"preferred":false},'
                         '{"label":"tree shadow","risk":0.0,"preferred":false}]}')
    by = {r.label: r for r in a.regions}
    for solid in ("trees", "buildings", "parked military vehicle"):
        assert by[solid].risk == 1.0 and not by[solid].preferred, solid
    assert by["paved road"].risk == 0.0 and by["paved road"].preferred
    assert by["tree shadow"].risk == 0.0                      # the ground near a tree keeps the model's number


def test_is_solid_reads_whole_words():
    for label in ("tree", "tree trunk", "concrete wall", "fence", "military tank", "parked car", "bus", "boulders",
                  "bicycles", "parked motorcycle", "blue pickup truck", "scooter"):
        assert is_solid(label), label
    for label in ("street", "dirt track", "vehicle tracks", "road between buildings", "car park", "tree shadow",
                  "concrete curb", "small puddle", "person", "grass under trees"):
        assert not is_solid(label), label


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


def test_label_memory_damps_one_odd_answer():
    """ROAM averages each label over the last three answers: the puddle called 0.8 once between two 0.2s
    moves a third of the way; a solid thing stays 1.0; n=1 is the answer as it is."""
    def answer(puddle, tank=1.0):
        return Assessment("yard", "", [Region("small puddle", puddle, False), Region("parked tank", tank, False),
                                       Region("concrete road", 0.0, True)])
    mem = LabelMemory(3)
    mem.smooth(answer(0.2))
    mem.smooth(answer(0.2))
    got = {r.label: r for r in mem.smooth(answer(0.8, tank=0.0)).regions}
    assert abs(got["small puddle"].risk - 0.4) < 1e-6
    assert got["parked tank"].risk == 1.0
    assert got["concrete road"].risk == 0.0 and got["concrete road"].preferred
    for _ in range(3):
        out = mem.smooth(answer(0.8))
    assert abs({r.label: r.risk for r in out.regions}["small puddle"] - 0.8) < 1e-6   # a real change gets there
    raw = answer(0.8)
    assert LabelMemory(1).smooth(raw) is raw


def test_the_prompt_bans_places_in_labels_and_one_surface_twice():
    text = system_prompt()
    assert '"left"' in text and "two labels" in text and "always 1.0" in text


def test_two_things_in_one_label_are_split():
    a = parse_assessment('{"scene":"","notes":"","regions":['
                         '{"label":"grass and trees","risk":0.0,"preferred":false},'
                         '{"label":"wet concrete road","risk":0.2,"preferred":true},'
                         '{"label":"rocks, gravel","risk":0.4,"preferred":false}]}')
    by = {r.label: r for r in a.regions}
    assert set(by) == {"grass", "trees", "wet concrete road", "rocks", "gravel"}
    assert by["trees"].risk == 1.0 and by["grass"].risk == 0.0
    assert by["wet concrete road"].preferred and by["gravel"].risk == 0.4


def test_a_surface_with_something_on_it_stays_one_label():
    a = parse_assessment('{"scene":"","notes":"","regions":[{"label":"road with puddles","risk":0.2,"preferred":true}]}')
    assert [r.label for r in a.regions] == ["road with puddles"] and a.regions[0].preferred


def test_a_vlm_server_still_loading_says_so():
    """Nothing on the port (vLLM loading after a boot): a plain reason, not a raw URLError."""
    import socket
    from ugv_semantics.vlm_client import OpenAICompatClient
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()                                   # a free port: nothing listens there
    r = OpenAICompatClient(base_url=f"http://127.0.0.1:{port}/v1", timeout_s=2.0).assess(
        np.zeros((48, 64, 3), np.uint8))
    assert not r.ok and "not up yet" in r.error and "URLError" not in r.error


def test_sam_gets_the_preferred_surface_and_the_most_telling_labels():
    """8 labels made SAM 3.1 ~1 Hz (2026-12-13): at most 5, the road and the extremes kept."""
    from ugv_semantics.risk_image import pick_prompts
    regs = [Region("asphalt road", 0.0, True), Region("concrete sidewalk", 0.0, False),
            Region("grass verge", 0.4, False), Region("blue dumpster", 1.0, False),
            Region("small puddle", 0.2, False), Region("person", 1.0, False),
            Region("gravel patch", 0.3, False), Region("parked car", 1.0, False)]
    got = [r.label for r in pick_prompts(regs, 5, 0.5)]
    assert got == ["asphalt road", "concrete sidewalk", "blue dumpster", "person", "parked car"]
    assert pick_prompts(regs[:3], 5, 0.5) == regs[:3]            # few: all, in order
    assert pick_prompts(regs, 0, 0.5) == regs                    # 0 = no cap



def test_windows_and_doors_are_solid():
    """2026-12-13 in the carport: "window with curtains" came back 0.0."""
    assert is_solid("window with curtains") and is_solid("garage door") and is_solid("blue dumpster")
    assert not is_solid("garage floor")                      # the ground by them keeps the model's number


def test_a_roof_is_judged_by_its_height():
    """2026-12-13: the carport's "metal roof structure" came back 0.0 (drive on it). The LiDAR's height decides."""
    from ugv_semantics.overhead import Height, is_overhead, judge
    assert is_overhead("metal roof structure") and is_overhead("tree canopy") and is_overhead("sky")
    assert not is_overhead("roof shadow on the floor") and not is_overhead("light grey gravel")
    roof = Region("metal roof structure", 0.0, True)
    high = judge(roof, Height(200, 2.6, 2.8))
    assert high.region is None and high.note == "overhead 2.6 m"              # under it: paints no ground
    low = judge(roof, Height(200, 1.9, 2.1))
    assert low.region.risk == 1.0 and not low.region.preferred and "too low" in low.note
    unseen = judge(roof, None)
    assert unseen.region is None and "unseen" in unseen.note
    floor = Region("red concrete floor", 0.0, True)
    assert judge(floor, Height(500, 0.0, 0.05)).region == floor             # the ground keeps its risk
    sign = judge(Region("street sign", 1.0, False), Height(40, 2.7, 2.9))
    assert sign.region is None                                              # anything all above: overhead
    assert judge(Region("street sign", 1.0, False), Height(5, 2.7, 2.9)).region is not None   # too few points


def test_label_heights_and_the_projection():
    from ugv_semantics.overhead import label_heights, project
    # x-ahead camera frame: 5 m ahead on the axis lands at the centre; 1 m up lands above it
    uv, idx = project(np.array([[5.0, 0.0, 0.0], [5.0, 0.0, 1.0], [-5.0, 0.0, 0.0]]), 400, 400, 320, 240,
                      (480, 640), body=True)
    assert idx.tolist() == [0, 1] and tuple(uv[0]) == (320, 240) and uv[1][1] < 240
    m = np.zeros((480, 640), bool)
    m[:240, :] = True                                                        # the upper half
    hs = label_heights({"roof": m, "none": np.zeros_like(m)}, np.array([[10, 10], [10, 400], [20, 20]]),
                       np.array([2.6, 0.0, 2.8]))
    assert hs["roof"].points == 2 and abs(hs["roof"].mid - 2.7) < 1e-9 and "none" not in hs



def test_a_roof_the_lidar_cannot_see_is_above_the_camera():
    """The upside-down MID-360 does not see the roof right over the vehicle; the camera's rays to it go up."""
    import math
    from ugv_semantics.overhead import judge, min_elevation_deg
    p = math.radians(5.5)                                   # optical -> ground, pitched 5.5 deg down
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    R = ry @ np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    top = np.zeros((481, 640), bool)
    top[:128, :] = True                                     # the roof's rows on 2026-12-13
    whole = np.zeros_like(top)
    whole[:400, :] = True                                   # down past the horizon: can be anything
    assert min_elevation_deg(top, 395.2, 395.2, 320, 240.5, R) > 3.0
    assert min_elevation_deg(whole, 395.2, 395.2, 320, 240.5, R) < 0.0
    roof = Region("metal roof structure", 0.0, False)
    assert judge(roof, None, above_m=2.03).note == "overhead, above 2.0 m (camera)"
    assert judge(roof, None).note == "overhead (height unseen)"
