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

RISK_SCALE = """\
"risk" is a number from 0.0 to 1.0 with this meaning:
  0.0  ideal to drive on (paved or gravel road, firm dirt trail)
  0.3  drivable with care (short grass, firm field, shallow loose gravel)
  0.6  avoid if there is another way (tall grass that may hide rocks, soft ground, thick bushes)
  0.8  dangerous (mud, standing water, a ditch, a steep drop, large rocks)
  1.0  never: a collision or the loss of the vehicle (tree trunk, deep water, cliff edge, person, animal, vehicle, wall)"""

DEFAULT_VEHICLE = (
    "a tracked unmanned ground vehicle, 2.45 m long, 1.59 m wide and 1.12 m tall, "
    "on rubber tracks. It can climb steps lower than about 0.2 m and slopes up to "
    "about 25 degrees, and it must never enter water or deep mud"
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
at most {MAX_REGIONS}.

For each one give:
"label": a short, concrete noun phrase (1 to 3 words) for something VISIBLE in the
image, as you would name it to find it: "dirt trail", "gravel road", "tall grass",
"mud puddle", "standing water", "fallen log", "tree trunk", "rock", "ditch", "person".
Never a sentence, never an instruction, never an adjective about risk.
{RISK_SCALE}
"preferred": true only for the surface the vehicle should stay on when it has a choice.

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
        label = normalize_label(item.get("label", ""))
        try:
            risk = float(item.get("risk"))
        except (TypeError, ValueError):
            continue
        if not label or risk != risk:  # empty, or NaN
            continue
        risk = min(1.0, max(0.0, risk))
        preferred = bool(item.get("preferred", False))
        prev = by_label.get(label)
        if prev is None or risk > prev.risk:
            by_label[label] = Region(label, risk, preferred and (prev is None or prev.preferred))
    if not by_label:
        raise ValueError("no usable region in the answer")

    regions = list(by_label.values())[:MAX_REGIONS]
    return Assessment(scene=str(obj.get("scene", "")).strip()[:120],
                      notes=str(obj.get("notes", "")).strip()[:200],
                      regions=regions)
