"""What the VLM is asked, and what a valid answer looks like. No ROS, no torch.

The answer is a small table:

    {"scene": "forest trail, wet",
     "regions": [{"label": "dirt trail", "risk": 0.1, "preferred": true},
                 {"label": "mud puddle", "risk": 0.8, "preferred": false}],
     "notes": "stay on the trail"}

Two consumers shape it. SAM 3 reads each `label` as a text prompt, so labels
must be short concrete noun phrases — SAM 3 segments "fallen log", it does not
segment "be careful of the log on the left". And the terrain map reads `risk`
as a cost, so it must be a number in [0, 1] with a fixed meaning (RISK_SCALE),
or two answers about the same mud will disagree by 0.4 for no reason.

vLLM enforces SCHEMA during decoding (structured outputs), so the server's
answers always parse. parse_assessment() still validates everything, because
the transformers backend and any other server do not enforce anything, and
because the planner must never see a table it cannot trust.
"""

from __future__ import annotations

import json
import re
from collections import deque
from dataclasses import dataclass, field
from typing import List

MAX_REGIONS = 8
MAX_LABEL_CHARS = 40

SCHEMA = {
    "type": "object",
    "properties": {
        "scene": {"type": "string"},
        "regions": {
            "type": "array",
            "minItems": 1,
            "maxItems": MAX_REGIONS,
            "items": {
                "type": "object",
                "properties": {
                    "label": {"type": "string"},
                    "risk": {"type": "number"},
                    "preferred": {"type": "boolean"},
                },
                "required": ["label", "risk", "preferred"],
                "additionalProperties": False,
            },
        },
        "notes": {"type": "string"},
    },
    "required": ["scene", "regions", "notes"],
    "additionalProperties": False,
}

# 2026-12-10, from the vehicle: "puddles 0.8" on a concrete yard, and the planner went round a small puddle toward a
# parked vehicle. Water is graded by how big and deep it looks, and anything solid is 1.0, not 0.0.
RISK_SCALE = """\
"risk" is a number from 0.0 to 1.0 with this meaning:
  0.0  ideal to drive on (paved, concrete or gravel road, firm dirt trail)
  0.2  fine, the tracks go through it (a wet road, a small shallow puddle or wet patch on a hard road or trail,
       short grass, a firm field)
  0.4  better avoided when that is easy (a wide shallow puddle, loose sand or gravel, a soft field)
  0.6  avoid if there is another way (tall grass that may hide rocks, soft muddy ground, thick bushes)
  0.8  dangerous (deep mud, a pond or flooded stretch whose bottom you cannot see, a ditch, a steep drop, large rocks)
  1.0  never: a collision or the loss of the vehicle (deep or flowing water, cliff edge, and anything solid it would
       hit: tree trunk, wall, building, fence, railing, pole, parked vehicle, person, animal)
Judge water by its size and depth, not by being water: a puddle on a hard road is 0.2, and swerving around it
toward something solid is far worse than driving through it."""

DEFAULT_VEHICLE = (
    "a tracked unmanned ground vehicle, 2.45 m long, 1.59 m wide and 1.12 m tall, "
    "on rubber tracks. It can climb steps lower than about 0.2 m and slopes up to "
    "about 25 degrees. Its tracks drive through wet ground and shallow puddles on a "
    "firm surface without trouble, but it must not enter deep water, flooded ground "
    "or deep mud"
)


# The word limits on "scene" and "notes" are for speed. An answer's time is
# almost all decoding (~14 tokens/s for the 8B model in BF16 on the Spark), and
# free-form lines were a third of the tokens: limited, 130 -> 90 tokens and
# 9.3 -> 6.5 s on the same frame, with the same labels. A maxLength in SCHEMA
# instead is worse than nothing: the grammar cut "scene" mid-word and the model
# filled the rest of max_tokens with whitespace.
def system_prompt(vehicle: str = DEFAULT_VEHICLE) -> str:
    return f"""You are the terrain-perception module of {vehicle}.

You see one image from the camera on the front of the vehicle. List the distinct
ground surfaces and obstacles in it that matter for driving, most important first,
at most {MAX_REGIONS}. Only what is on the ground where the vehicle could drive or
hit: not the sky, not tree crowns or leaves overhead, not things far beyond the path,
not the vehicle you are on and not the people riding on it. Name what is coming up
too, not only what is nearest. One thing per label ("grass", "trees"; not "grass and
trees"). Never put a place in a label ("left", "right", "ahead", "near"), and never give
one surface two labels ("road" and "concrete road").
Obstacles (trees, buildings, walls, fences, poles, vehicles, bicycles, motorcycles, people)
are always 1.0.

For each one give:
"label": a short, concrete noun phrase (1 to 3 words) for something VISIBLE in the
image, as you would name it to find it: "dirt trail", "concrete road", "tall grass",
"small puddle", "flooded road", "deep mud", "fallen log", "tree trunk", "parked vehicle",
"rock", "ditch", "person". Name small and large water differently, so each gets its own risk.
Never a sentence, never an instruction, never an adjective about risk.
{RISK_SCALE}
"preferred": true only for the one surface the vehicle should stay on when it has a choice
(the road or the trail), false for everything else.

If a sign or marking is readable (for example "road closed" or "no entry"),
let it change the risks.
"scene" is at most 8 words naming the place. "notes" is at most 12 words of advice.
Reply with the JSON object only."""


def user_prompt(context: str = "") -> str:
    text = "Assess the terrain in this image for the vehicle."
    if context:
        text += f" Mission context: {context}"
    return text


# ── parsing ──────────────────────────────────────────────────────────────────

@dataclass
class Region:
    label: str
    risk: float
    preferred: bool


@dataclass
class Assessment:
    scene: str
    notes: str
    regions: List[Region] = field(default_factory=list)

    def labels(self) -> List[str]:
        return [r.label for r in self.regions]

    def to_json(self) -> str:
        return json.dumps({
            "scene": self.scene,
            "regions": [{"label": r.label, "risk": round(r.risk, 3), "preferred": r.preferred}
                        for r in self.regions],
            "notes": self.notes,
        })


_THINK = re.compile(r"<think>.*?</think>", re.DOTALL | re.IGNORECASE)
_FENCE = re.compile(r"```(?:json)?", re.IGNORECASE)
_SPACES = re.compile(r"\s+")


# ── what the model may not get wrong ─────────────────────────────────────────
# Something solid is 1.0 and never "preferred", whatever the model answers: the 8B model gave
# "trees=0.0*, buildings=0.0*" (preferred!) on a road between them (2026-12-10). Whole words: "street" is not
# "tree", "track" is not "truck". A label that also names ground ("tree shadow", "road between buildings",
# "car park") is the ground near the thing and keeps the model's number. People and animals are left to the
# model and to the LiDAR, which sees them: a "people" label on the riders on the deck would paint the road
# just ahead of the vehicle.
SOLID_WORDS = frozenset('''
tree trees trunk trunks stump stumps building buildings house houses hut huts shed sheds wall walls fence fences
railing railings guardrail guardrails pole poles post posts pillar pillars column columns bollard bollards gate
gates barrier barriers barricade barricades vehicle vehicles car cars truck trucks tank tanks bus buses jeep jeeps
van vans motorcycle motorcycles motorbike motorbikes container containers boulder boulders bench benches
bicycle bicycles bike bikes scooter scooters moped mopeds pickup pickups suv sedan lorry lorries cart carts
trolley trolleys trailer trailers tractor tractors forklift forklifts wheelbarrow rickshaw becak cone cones
barrel barrels drum drums crate crates pallet pallets
window windows door doors doorway doorways shutter shutters curtain curtains cabinet cabinets shelf shelves
rack racks box boxes bin bins dumpster dumpsters
'''.split())
GROUND_WORDS = frozenset('''
road roads street streets path paths trail trails track tracks ground soil dirt gravel grass lawn field shadow
shadows shade under near beside between floor pavement yard park parking lot puddle puddles mud water leaves
'''.split())
_WORDS = re.compile(r"[a-z]+")


_JOINS = re.compile(r"\s*(?:,|&|\band\b)\s*")       # not "with": "road with puddles" is one surface


def split_label(label: str) -> List[str]:
    """One thing per label: "grass and trees" -> ["grass", "trees"]. The model joined them (2026-12-10) and
    gave the pair 0.0, so SAM painted the trees as free ground; apart, each finds its own mask and the trees
    their 1.0."""
    return [p for p in (normalize_label(x) for x in _JOINS.split(label)) if p]


def is_solid(label: str) -> bool:
    """A label naming something solid the vehicle would hit (and not the ground near it)."""
    words = set(_WORDS.findall(label.lower()))
    return bool(words & SOLID_WORDS) and not (words & GROUND_WORDS)


def normalize_label(label: str) -> str:
    """Lower-case, single-spaced, no punctuation at the ends, bounded length."""
    s = _SPACES.sub(" ", str(label)).strip().strip(".,;:!\"'").lower()
    return s[:MAX_LABEL_CHARS].strip()


def _first_json_object(text: str) -> dict:
    text = _FENCE.sub("", _THINK.sub("", text))
    start = text.find("{")
    if start < 0:
        raise ValueError("no JSON object in the answer")
    obj, _ = json.JSONDecoder().raw_decode(text[start:])
    if not isinstance(obj, dict):
        raise ValueError("the answer is JSON but not an object")
    return obj


def parse_assessment(text: str) -> Assessment:
    """A model's raw answer -> a validated Assessment. Raises ValueError.

    Tolerant of what reasoning models wrap around JSON (a <think> block, code
    fences, a sentence before it) and strict about what is inside: every region
    needs a non-empty label and a numeric risk, which is clamped to [0, 1].
    Duplicate labels keep the HIGHER risk — when the model contradicts itself
    about the same thing, believing the cautious half is the safe direction.
    """
    obj = _first_json_object(text)
    raw_regions = obj.get("regions")
    if not isinstance(raw_regions, list) or not raw_regions:
        raise ValueError("no regions in the answer")

    by_label: dict[str, Region] = {}
    for item in raw_regions:
        if not isinstance(item, dict):
            continue
        try:
            risk = float(item.get("risk"))
        except (TypeError, ValueError):
            continue
        if risk != risk:  # NaN
            continue
        risk = min(1.0, max(0.0, risk))
        for label in split_label(str(item.get("label", ""))):
            r, preferred = risk, bool(item.get("preferred", False))
            if is_solid(label):
                r, preferred = 1.0, False
            prev = by_label.get(label)
            if prev is None or r > prev.risk:
                by_label[label] = Region(label, r, preferred and (prev is None or prev.preferred))
    if not by_label:
        raise ValueError("no usable region in the answer")

    regions = list(by_label.values())[:MAX_REGIONS]
    return Assessment(scene=str(obj.get("scene", "")).strip()[:120],
                      notes=str(obj.get("notes", "")).strip()[:200],
                      regions=regions)


class LabelMemory:
    """Each label's risk, the mean over the last `n` answers that named it (ROAM, Miki et al.: the last three
    answers averaged "to stabilize labeling decisions"). One answer gave the parked tank 0.0 between two that
    gave it 1.0 (2026-12-10); averaged, a single odd answer moves a label a third of the way, not all of it.
    Solid things stay 1.0 (is_solid). n = 1: the answer as it is."""

    def __init__(self, n: int = 3):
        self.n = max(1, int(n))
        self.past: deque = deque(maxlen=self.n)

    def smooth(self, a: Assessment) -> Assessment:
        self.past.append({r.label: r.risk for r in a.regions})
        if self.n == 1:
            return a
        regions = []
        for r in a.regions:
            seen = [h[r.label] for h in self.past if r.label in h]
            risk = 1.0 if is_solid(r.label) else sum(seen) / len(seen)
            regions.append(Region(r.label, risk, r.preferred))
        return Assessment(scene=a.scene, notes=a.notes, regions=regions)
