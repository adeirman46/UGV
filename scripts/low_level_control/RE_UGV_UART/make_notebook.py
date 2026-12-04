"""Builds RE_UGV_UART/uart_reverse.ipynb: the reverse-engineering report, results first."""
import nbformat as nbf

nb = nbf.v4.new_notebook()
md, code = nbf.v4.new_markdown_cell, nbf.v4.new_code_cell
cells = []

# ── Title and results ───────────────────────────────────────────────────────
cells.append(md(r"""# CH32V003 S.Bus → UART, reverse engineered

```
BAYCKRC receiver ──S.Bus──▶ CH32V003 module ──UART──▶ UGV controller
                                              └──▶ USB-TTL adapter (listening)
```

What the module sends to the UGV controller, field by field, so a Teensy can send it instead and the module
can go. Every number below comes from recordings in `logs/`, made with

```
python3 uart_sniff.py --decode --changes --log logs/<name>.log
```

## Results so far

**Line: 100000 baud · 8E2 · not inverted · one 15-byte frame every 22 ms (45.5 per second)**

![one frame](img/02_frame_layout.png)

| Bytes | Field | Values | |
|---|---|---|---|
| 0 | start | `0xDC` | decoded |
| 1 | check | CRC-8 (poly 0x07, init 0) of bytes 2–12 | decoded |
| 2–3 | **rotate** (CH4, left stick L/R) | **0** rotate left · **20000** no rotation · **40000** rotate right | decoded |
| 4–5 | **rotation speed** (CH3, right stick in N) | **20000** stop · **40000** max speed (0–20000: not used) | decoded |
| 6–7 | **steering** (CH1) | **0** full left · **20000** centre · **40000** full right | decoded |
| 8–9 | **throttle** (CH2) | **20000** stop · **40000** max throttle (0–20000, stick below centre: not used); the same in D and R | decoded |
| 10 | **gear** (CH7) | **`0x82`** R · **`0x86`** N · **`0x8A`** D · `0x00` radio lost | decoded |
| 11 | | `0x00` | |
| 12 | **link** | **`0xFF`** S.Bus arriving · **`0x00`** radio lost | decoded |
| 13 | | `0xCD` | |
| 14 | check | CRC-8 (poly 0x07, init 0) of bytes 0–13 | decoded |

Direction is the gear byte alone: reversing at full throttle is gear `0x82` with throttle 40000, the same
throttle value as forward. The right stick drives **throttle (bytes 8–9) in D and R**, and **rotation speed
(bytes 4–5) in N**. When the radio is lost the module sends a neutral frame by itself: every channel 20000,
gear and link bytes 0.

A channel's value is **40 × (µs − 1000)**: the remote's 1000 / 1500 / 2000 µs become 0 / 20000 / 40000,
with the full 11-bit S.Bus resolution (one step = 24.4 counts).

## Contents

1. [The line: why 8E2](#1.-The-line:-why-8E2)
2. [The frame and its two CRCs](#2.-The-frame-and-its-two-CRCs)
3. [Gear: D, N, R](#3.-Gear:-D,-N,-R)
4. [Steering, in D](#4.-Steering,-in-D)
5. [Throttle, in D](#5.-Throttle,-in-D)
6. [Throttle, in R](#6.-Throttle,-in-R)
7. [Pivot: rotating in place, in N](#7.-Pivot:-rotating-in-place,-in-N)
8. [Radio lost: the failsafe frame](#8.-Radio-lost:-the-failsafe-frame)
9. [Field map](#9.-Field-map)
10. [Building a frame](#10.-Building-a-frame)
11. [Still open](#11.-Still-open)"""))

# ── Setup ───────────────────────────────────────────────────────────────────
cells.append(md(r"""### Setup

Helpers used by every section: read a log, check the CRCs, decode a frame, analyse one control."""))

cells.append(code(r'''from pathlib import Path
from collections import Counter

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from IPython.display import display

HERE = Path.cwd()       # scripts/low_level_control/RE_UGV_UART
LOGS = HERE / "logs"    # recordings: uart_sniff.py --log logs/<name>.log
IMG = HERE / "img"      # every figure is saved here too
IMG.mkdir(exist_ok=True)
plt.rcParams.update({"figure.dpi": 110, "axes.grid": True, "grid.alpha": 0.3, "axes.titleweight": "bold"})
pd.set_option("display.width", 140)

CH = ["A", "B", "C", "D"]                    # uint16 channels: bytes 2-3, 4-5, 6-7, 8-9
GEARS = {0x82: "R", 0x86: "N", 0x8A: "D"}    # byte 10
GEAR_BYTE = {g: b for b, g in GEARS.items()}


def load(path):
    """A uart_sniff.py log (seconds, then the bytes in hex) -> DataFrame(t, raw)."""
    rows = []
    for line in Path(path).read_text().splitlines():
        parts = line.split()
        if len(parts) >= 2:
            rows.append((float(parts[0]), bytes.fromhex("".join(parts[1:]))))
    return pd.DataFrame(rows, columns=["t", "raw"])


def crc8(data, poly=0x07, init=0x00):
    """CRC-8: poly 0x07, init 0, no reflection, no final xor (also called CRC-8/SMBUS)."""
    c = init
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ poly) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def decode(p):
    """One 15-byte frame -> its fields, or None if it is not one."""
    if len(p) != 15 or p[0] != 0xDC:
        return None
    d = {c: p[2 + 2 * i] << 8 | p[3 + 2 * i] for i, c in enumerate(CH)}
    d.update(b10=p[10], b11=p[11], b12=p[12], b13=p[13],
             crc_ok=crc8(p[2:13]) == p[1] and crc8(p[:14]) == p[14])
    return d


def decode_log(name):
    """logs/<name> -> DataFrame of decoded frames (t, A, B, C, D, b10..b13, crc_ok)."""
    raw = load(LOGS / name)
    dec = raw["raw"].map(decode)
    ok = dec.notna()
    f = pd.DataFrame(list(dec[ok]), index=raw.index[ok])
    f.insert(0, "t", raw["t"][ok])
    return f


def us(value):
    """Channel value -> the remote's pulse width."""
    return 1000 + value / 40


def held_positions(f, ch, names, tol=500):
    """The positions channel `ch` held, in order: [(start time, name)]; `names` maps value -> name."""
    seq = []
    for t, v in zip(f.t, f[ch]):
        n = next((name for value, name in names.items() if abs(v - value) <= tol), None)
        if n and (not seq or seq[-1][1] != n):
            seq.append((t, n))
    return seq


def link_ok(f, log):
    """Only the frames sent while S.Bus arrived (byte 12 = 0xFF); says how many were left out."""
    lost = int((f.b12 != 0xFF).sum())
    if lost:
        print(f"{log}: {lost} of {len(f)} frames were sent with the radio link lost (section 8); left out")
    return f[f.b12 == 0xFF]


def analyze_control(log, title, first_end, other_end, image, rest_name="rest", ignore=()):
    """One control's recording: which channel(s) it drives, their ends, a plot, the positions held.
    `first_end` names the end the stick was moved to first. Returns rows for the field map."""
    path = LOGS / log
    if not path.exists():
        print(f"Not recorded yet. Record it with:\n    python3 uart_sniff.py --decode --changes --log logs/{log}")
        return []
    f = link_ok(decode_log(log), log)
    if f.empty:
        print(f"{log}: no frames yet (still recording?)")
        return []
    spans = {c: int(f[c].max() - f[c].min()) for c in CH}
    biggest = max(v for c, v in spans.items() if c not in ignore)
    # A channel this control drives swings most of its range. Another axis nudged while holding the remote,
    # or the receiver's +-1 step jitter (25-49 counts), moves far less.
    moved = [c for c in CH if c not in ignore and spans[c] >= max(2000, 0.5 * biggest)]
    if not moved:
        print(f"{log}: no channel moved beyond the jitter ({spans})")
        return []
    gear = GEARS.get(int(f.b10.mode()[0]), "?")

    ends = {}
    for c in moved:
        lo, hi, rest = int(f[c].min()), int(f[c].max()), int(f[c].mode()[0])
        lo_first = f.t[f[c] == lo].iloc[0] < f.t[f[c] == hi].iloc[0]
        ends[c] = [(lo, first_end if lo_first else other_end), (rest, rest_name),
                   (hi, other_end if lo_first else first_end)]

    fig, ax = plt.subplots(figsize=(11, 3.6))
    for c in CH:
        mine = c in moved
        ax.plot(f.t, f[c], lw=2.2 if mine else 0.8, alpha=1 if mine else 0.5,
                label=f"{c} (bytes {2 + 2 * CH.index(c)}-{3 + 2 * CH.index(c)})" + ("  <- this control" if mine else ""))
    for c in moved:
        for v, n in ends[c]:
            ax.axhline(v, color="gray", lw=0.6, ls=":")
            ax.annotate(f" {c} {n} = {v}", (1.0, v), xycoords=("axes fraction", "data"), va="center", fontsize=9)
    ax.set_title(f"{title}   ({log}, gear byte: {gear})")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("channel value")
    ax.legend(loc="upper left", fontsize=8, ncol=2)
    fig.tight_layout()
    fig.savefig(IMG / image, bbox_inches="tight")
    plt.show()

    rows = []
    for c in moved:
        print(f"channel {c} (bytes {2 + 2 * CH.index(c)}-{3 + 2 * CH.index(c)}):")
        display(pd.DataFrame([{"position": n, "value": v, "bytes (hex)": f"{v >> 8:02X} {v & 0xFF:02X}",
                               "remote (us)": round(us(v))} for v, n in ends[c]]).set_index("position"))
        seq = held_positions(f, c, {v: n for v, n in ends[c]})
        print("held, in order: " + " -> ".join(f"{n} ({t:.1f} s)" for t, n in seq))
        rows.append({"field": title if len(moved) == 1 else f"{title}: channel {c}",
                     "bytes": f"{2 + 2 * CH.index(c)}-{3 + 2 * CH.index(c)}", "channel": c,
                     "values": " / ".join(f"{v} {n}" for v, n in ends[c]), "recorded in": log})
    others = {c: s for c, s in spans.items() if c not in moved and c not in ignore and s > 100}
    if others:
        print("also moved, not by this control (another axis nudged while holding the remote): "
              + ", ".join(f"{c} by {s}" for c, s in others.items()))
    print(f"{len(f)} frames, all CRCs ok: {bool(f.crc_ok.all())}")
    return rows


def analyze_gesture(log, title, first_name, other_name, image):
    """A stick moved between two positions and rest, possibly moving several channels at once (a diagonal):
    every channel's value in each position, and a plot with the positions shaded. `first_name` is the
    position reached first. Returns rows for the field map."""
    path = LOGS / log
    if not path.exists():
        print(f"Not recorded yet. Record it with:\n    python3 uart_sniff.py --decode --changes --log logs/{log}")
        return []
    f = link_ok(decode_log(log), log)
    if f.empty:
        print(f"{log}: no frames yet (still recording?)")
        return []
    spans = {c: int(f[c].max() - f[c].min()) for c in CH}
    biggest = max(spans.values())
    moved = [c for c in CH if spans[c] >= max(2000, 0.5 * biggest)]
    if not moved:
        print(f"{log}: no channel moved beyond the jitter ({spans})")
        return []

    def two_sided(c):
        rest = f[c].mode()[0]
        return min(rest - f[c].min(), f[c].max() - rest)

    # The channel that tells the two positions apart swings both ways from rest (left / right);
    # a channel that moves the same way for both (down) cannot.
    driver = max(moved, key=two_sided)
    if two_sided(driver) < 0.25 * spans[driver]:
        driver = max(moved, key=spans.get)
    v = f[driver]
    rest, lo, hi = int(v.mode()[0]), int(v.min()), int(v.max())
    span = hi - lo
    low_ok, high_ok = rest - lo > 0.2 * span, hi - rest > 0.2 * span

    def classify(x):
        if low_ok and x <= rest - 0.8 * (rest - lo):
            return "low"
        if high_ok and x >= rest + 0.8 * (hi - rest):
            return "high"
        if abs(x - rest) <= 0.05 * span:
            return "rest"
        return None

    cls = v.map(classify)
    t_low = f.t[cls == "low"].min() if low_ok else np.inf
    t_high = f.t[cls == "high"].min() if high_ok else np.inf
    names = {"rest": "rest", "low": first_name if t_low <= t_high else other_name,
             "high": other_name if t_low <= t_high else first_name}
    label = cls.map(names)

    fig, ax = plt.subplots(figsize=(11, 3.8))
    shade = {first_name: "tab:blue", other_name: "tab:orange"}
    start, cur = f.t.iloc[0], label.iloc[0]
    for t, lab in zip(list(f.t[1:]) + [f.t.iloc[-1]], list(label[1:]) + [None]):
        if lab != cur:
            if cur in shade:
                ax.axvspan(start, t, color=shade[cur], alpha=0.12)
            start, cur = t, lab
    for c in CH:
        mine = c in moved
        ax.plot(f.t, f[c], lw=2.2 if mine else 0.8, alpha=1 if mine else 0.5,
                label=f"{c} (bytes {2 + 2 * CH.index(c)}-{3 + 2 * CH.index(c)})" + ("  <- moves" if mine else ""))
    for n, color in shade.items():
        ax.axvspan(np.nan, np.nan, color=color, alpha=0.25, label=f"shaded: {n}")
    ax.axhline(20000, color="k", lw=0.6, ls="--")
    ax.set_title(f"{title}   ({log}, gear byte: {GEARS.get(int(f.b10.mode()[0]), '?')})")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("channel value")
    ax.legend(loc="upper left", fontsize=8, ncol=2)
    fig.tight_layout()
    fig.savefig(IMG / image, bbox_inches="tight")
    plt.show()

    rows = []
    for pos in ("rest", first_name, other_name):
        sel = f[label == pos]
        if len(sel):
            rows.append({"position": pos, "frames": len(sel), **{c: int(sel[c].median()) for c in CH}})
    table = pd.DataFrame(rows).set_index("position")
    print("every channel's value (median) in each position:")
    display(table)
    seq = []
    for t, lab in zip(f.t, label):
        if isinstance(lab, str) and (not seq or seq[-1][1] != lab):
            seq.append((t, lab))
    print("held, in order: " + " -> ".join(f"{n} ({t:.1f} s)" for t, n in seq))
    print(f"{len(f)} frames, all CRCs ok: {bool(f.crc_ok.all())}")
    return [{"field": f"{title}: channel {c}", "bytes": f"{2 + 2 * CH.index(c)}-{3 + 2 * CH.index(c)}",
             "channel": c, "values": " / ".join(f"{table.loc[p, c]} {p}" for p in table.index),
             "recorded in": log} for c in moved]


FIELD_MAP = []   # filled by the sections below
print("recordings:", ", ".join(p.name for p in sorted(LOGS.glob("*.log"))))'''))

# ── 1. Line ─────────────────────────────────────────────────────────────────
cells.append(md(r"""## 1. The line: why 8E2

The CH32V003 has **one UART**. It receives S.Bus (100000 baud, 8E2) on its RX pin, so its TX pin, the line to
the UGV, runs with the same settings. Read as 8N1, the parity bit is taken for part of the next byte: one frame
splits into 13- and 14-byte "packets" that seem to change by themselves. Read as 8E2, every frame is 15 bytes.
Same wire, same five seconds:"""))

cells.append(code(r'''n1, e2 = load(LOGS / "framing_8N1.log"), load(LOGS / "framing_8E2.log")
fig, axes = plt.subplots(1, 2, figsize=(10, 3), sharey=True)
for ax, df, title, color in ((axes[0], n1, "read as 8N1: wrong", "tab:red"),
                             (axes[1], e2, "read as 8E2: right", "tab:green")):
    lens = Counter(map(len, df["raw"]))
    ax.bar([f"{k} bytes" for k in sorted(lens)], [lens[k] for k in sorted(lens)], color=color)
    ax.set_title(title)
axes[0].set_ylabel("packets")
fig.tight_layout()
fig.savefig(IMG / "01_framing.png", bbox_inches="tight")
plt.show()'''))

# ── 2. Frame ────────────────────────────────────────────────────────────────
cells.append(md(r"""## 2. The frame and its two CRCs

Byte 1 is a CRC-8 of the payload (bytes 2–12), byte 14 a CRC-8 of everything before it. Both are the plain
CRC-8 with polynomial 0x07. Every frame in every recording is checked, and so is the frame the module sends
with **no S.Bus at all**: the same format, every channel at 20000, gear byte and byte 12 at zero."""))

cells.append(code(r'''check = []
for path in sorted(LOGS.glob("*.log")):
    raw = load(path)
    frames = [p for p in raw["raw"] if decode(p)]
    check.append({"recording": path.name, "packets": len(raw), "15-byte frames": len(frames),
                  "both CRCs ok": sum(decode(p)["crc_ok"] for p in frames)})
display(pd.DataFrame(check).set_index("recording"))

NO_SBUS = bytes.fromhex("dc e4 4e 20 4e 20 4e 20 4e 20 00 00 00 cd 99")  # the module with no S.Bus in
print("no-S.Bus frame:", NO_SBUS.hex(" "), "->", {k: v for k, v in decode(NO_SBUS).items()})

p = e2["raw"].mode()[0]
fields = [(0, 0, "start", "#7f7f7f"), (1, 1, "CRC-8\nof 2..12", "#d62728"),
          (2, 3, "ROTATE\nA", "#1f77b4"), (4, 5, "ROTATION\nSPEED  B", "#ff7f0e"),
          (6, 7, "STEERING\nC", "#2ca02c"), (8, 9, "THROTTLE\nD", "#9467bd"),
          (10, 10, "GEAR", "#8c564b"), (11, 11, "", "#bcbd22"), (12, 12, "LINK", "#bcbd22"),
          (13, 13, "", "#7f7f7f"), (14, 14, "CRC-8\nof 0..13", "#d62728")]
fig, ax = plt.subplots(figsize=(12, 2.3))
for lo, hi, label, color in fields:
    ax.add_patch(plt.Rectangle((lo, 0), hi - lo + 1, 1, facecolor=color, alpha=0.25, edgecolor=color, lw=1.5))
    ax.text((lo + hi + 1) / 2, -0.15, label, ha="center", va="top", fontsize=9)
for i, b in enumerate(p):
    ax.text(i + 0.5, 0.5, f"{b:02X}", ha="center", va="center", family="monospace", fontsize=12)
    ax.text(i + 0.5, 1.1, str(i), ha="center", fontsize=8, color="gray")
ax.set_xlim(0, 15)
ax.set_ylim(-1.0, 1.3)
ax.axis("off")
ax.set_title("One frame (gear D, sticks at rest): 100000 baud 8E2, every 22 ms; byte numbers on top")
fig.tight_layout()
fig.savefig(IMG / "02_frame_layout.png", bbox_inches="tight")
plt.show()'''))

# ── 3. Gear ─────────────────────────────────────────────────────────────────
cells.append(md(r"""## 3. Gear: D, N, R

**Recorded** (`logs/DNR.log`): D → N → R → N → D, twice, sticks untouched.

**Result:** only byte 10 changes. Bits 3–2 hold the gear (R = 0, N = 1, D = 2); bits 7 and 1 are set while the
radio is on."""))

cells.append(code(r'''g = decode_log("DNR.log")
runs = []
for t, b in zip(g.t, g.b10):
    if not runs or runs[-1]["byte 10"] != f"0x{b:02X}":
        runs.append({"from (s)": round(t, 1), "gear": GEARS.get(b, "?"), "byte 10": f"0x{b:02X}"})
display(pd.DataFrame(runs).set_index("from (s)").T)

display(pd.DataFrame([{"gear": n, "byte 10": f"0x{b:02X}", "bits 7..0": f"{b:08b}", "(b10 >> 2) & 3": (b >> 2) & 3}
                      for b, n in GEARS.items()]).set_index("gear"))

level = {"R": 0, "N": 1, "D": 2}
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 4.2), sharex=True, gridspec_kw={"height_ratios": [2, 1]})
ax1.step(g.t, [level[GEARS[b]] for b in g.b10], where="post", color="tab:purple", lw=2.2)
ax1.set_yticks([0, 1, 2], ["R  0x82", "N  0x86", "D  0x8A"])
ax1.set_ylim(-0.4, 2.4)
ax1.set_title("Gear switch -> byte 10")
for c in CH:
    ax2.plot(g.t, g[c] - 20000, lw=1, label=c)
ax2.set_ylabel("channel - 20000")
ax2.set_xlabel("time (s)")
ax2.set_title("channels meanwhile: only the receiver's +-1 step jitter", fontsize=9, fontweight="normal")
ax2.legend(ncol=4, loc="upper right", fontsize=8)
fig.tight_layout()
fig.savefig(IMG / "03_gear_DNR.png", bbox_inches="tight")
plt.show()
FIELD_MAP.append({"field": "gear (CH7)", "bytes": "10", "channel": "byte 10",
                  "values": "0x82 R / 0x86 N / 0x8A D", "recorded in": "DNR.log"})'''))

# ── 4. Steering ─────────────────────────────────────────────────────────────
cells.append(md(r"""## 4. Steering, in D

**Recorded** (`logs/D_steer.log`): gear D; full left → centre → full right → centre, three times.

**Result:** steering is **channel C, bytes 6–7**: **0** full left, **20000** centre, **40000** full right.
Linear in the remote's pulse width, 40 counts per µs."""))

cells.append(code(r'''FIELD_MAP += analyze_control("D_steer.log", "steering (CH1)", "full left", "full right", "04_steering_D.png")'''))

cells.append(md(r"""The same recording as the remote's pulse width (value / 40 + 1000), and the resolution: the smallest step
between two values is one step of the receiver's 11-bit S.Bus value, 40000 / (1811 − 174) = 24.4 counts."""))

cells.append(code(r'''s = decode_log("D_steer.log")
steps = np.diff(np.sort(s.C.unique()))
print(f"{s.C.nunique()} different steering values; smallest step {steps.min()} counts "
      f"(one S.Bus step = {40000 / (1811 - 174):.1f})")
fig, ax = plt.subplots(figsize=(11, 2.8))
ax.plot(s.t, us(s.C), color="tab:green", lw=2)
ax.set_yticks([1000, 1250, 1500, 1750, 2000], ["1000 left", "1250", "1500 centre", "1750", "2000 right"])
ax.set_ylabel("remote (us)")
ax.set_xlabel("time (s)")
ax.set_title("Steering as the remote's pulse width")
fig.tight_layout()
fig.savefig(IMG / "04_steering_D_us.png", bbox_inches="tight")
plt.show()'''))

# ── 5. Throttle ─────────────────────────────────────────────────────────────
cells.append(md(r"""## 5. Throttle, in D

**Recorded** (`logs/D_throttle.log`): gear D; max throttle → stop (centre) → min → stop → max again, twice.

**Result:** throttle is **channel D, bytes 8–9**, on the same scale as steering:

| Stick | Value | Bytes 8–9 | Remote |
|---|---|---|---|
| **max throttle** | **40000** | `9C 40` | 2000 µs |
| **stop** (centre) | **~20000** | `4E 20` | 1500 µs |
| min (stick below centre) | 0 | `00 00` | 1000 µs, **not used** by the UGV |

So the useful range is 20000 (stop) to 40000 (max): **throttle % = (value − 20000) / 200**. The module still
sends the lower half if the stick goes there; the UGV does not use it (the remote's table: CH2 works over
1500–2000 µs only).

Channel **A** wobbled while the throttle moved, as **B** did while steering. On a mode-2 remote the throttle
shares the left stick with the rudder (CH4, steering pivot), and steering shares the right stick with the
elevator (CH3, throttle pivot): so A is most likely steering pivot and B throttle pivot. Section 6 confirms."""))

cells.append(code(r'''FIELD_MAP += analyze_control("D_throttle.log", "throttle (CH2)", "max throttle", "min (not used)",
                             "05_throttle_D.png", rest_name="stop")'''))

cells.append(md(r"""### Throttle in detail

As a percentage of the useful range, with the unused lower half shaded. And how exactly "stop" comes back:
the throttle stick does not spring back to precisely 20000."""))

cells.append(code(r'''th = decode_log("D_throttle.log")
pct = (th.D - 20000) / 200                      # 0 % at stop, 100 % at max
fig, ax = plt.subplots(figsize=(11, 3.4))
ax.axhspan(-100, 0, color="lightgray", alpha=0.5, label="below stop: not used by the UGV")
ax.axhspan(0, 100, color="tab:red", alpha=0.06, label="used: stop -> max")
ax.plot(th.t, pct, color="tab:red", lw=2)
ax.set_yticks([-100, -50, 0, 25, 50, 75, 100], ["min", "-50", "0 stop", "25", "50", "75", "100 max"])
ax.set_ylim(-110, 110)
ax.set_ylabel("throttle (%)")
ax.set_xlabel("time (s)")
ax.set_title("Throttle: (value - 20000) / 200")
ax.legend(loc="lower right", fontsize=8)
fig.tight_layout()
fig.savefig(IMG / "05_throttle_D_percent.png", bbox_inches="tight")
plt.show()

# "stop": every frame within 2.5 % of centre
stop = th.D[(th.D - 20000).abs() < 500]
print(f"max throttle reached: {th.D.max()} ({(th.D.max() - 20000) / 200:.0f} %) in "
      f"{(th.D == th.D.max()).sum()} frames")
print(f"stop (centre) values: {stop.min()} .. {stop.max()}, most often {stop.mode()[0]}; "
      f"that is {(stop.min() - 20000) / 200:+.1f} % .. {(stop.max() - 20000) / 200:+.1f} % of throttle")
counts = stop.value_counts().sort_index()
fig, ax = plt.subplots(figsize=(11, 2.6))
ax.bar(counts.index, counts.values, width=20, color="tab:red")
ax.axvline(20000, color="k", lw=0.8, ls="--")
ax.set_xlabel("channel D value while stopped")
ax.set_ylabel("frames")
near = ((stop - 20000).abs() <= 150).mean()
ax.set_title(f"Where 'stop' lands: {near:.0%} of stopped frames within +-150 counts (+-0.75 %) of 20000")
fig.tight_layout()
fig.savefig(IMG / "05_throttle_D_stop.png", bbox_inches="tight")
plt.show()'''))

cells.append(md(r"""## 6. Throttle, in R

**Recorded** (`logs/R_throttle.log`): gear R (the switch was flicked R → N → D → N → R in the first 5.4 s, then
stayed in R), then max throttle → stop → min (not used) → stop → max, twice.

**Result:** reverse does **not** change the throttle bytes. Channel D reads exactly as it does in D:
**40000** at max, **~20000** at stop, 0 at the unused min. The direction is carried only by the **gear byte**,
`0x82` for R. Reversing at full throttle is therefore gear R with channel D = 40000."""))

cells.append(code(r"""FIELD_MAP += analyze_control("R_throttle.log", "throttle (CH2), gear R", "max throttle", "min (not used)",
                             "06_throttle_R.png", rest_name="stop")"""))

cells.append(md(r"""The gear byte and the throttle together, and the throttle's values in D and in R side by side:"""))

cells.append(code(r"""r, d = decode_log("R_throttle.log"), decode_log("D_throttle.log")
runs = []
for t, b in zip(r.t, r.b10):
    if not runs or runs[-1][1] != b:
        runs.append((t, b))
print("gear byte: " + " -> ".join(f"{GEARS.get(b, hex(b))} ({t:.1f} s)" for t, b in runs))

level = {"R": 0, "N": 1, "D": 2}
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 4.4), sharex=True, gridspec_kw={"height_ratios": [1, 2]})
ax1.step(r.t, [level[GEARS[b]] for b in r.b10], where="post", color="tab:purple", lw=2.2)
ax1.set_yticks([0, 1, 2], ["R  0x82", "N  0x86", "D  0x8A"])
ax1.set_ylim(-0.4, 2.4)
ax1.set_title("gear byte (10)")
ax2.axhspan(-100, 0, color="lightgray", alpha=0.5, label="below stop: not used")
ax2.plot(r.t, (r.D - 20000) / 200, color="tab:red", lw=2, label="throttle, channel D")
ax2.set_yticks([-100, 0, 50, 100], ["min", "0 stop", "50", "100 max"])
ax2.set_ylim(-110, 110)
ax2.set_ylabel("throttle (%)")
ax2.set_xlabel("time (s)")
ax2.set_title("throttle in R: the same values as in D")
ax2.legend(loc="lower right", fontsize=8)
fig.tight_layout()
fig.savefig(IMG / "06_throttle_R_gear.png", bbox_inches="tight")
plt.show()

def summary(f, gear):
    stop = f.D[(f.D - 20000).abs() < 500]
    return {"gear": gear, "byte 10": f"0x{GEAR_BYTE[gear]:02X}", "max": int(f.D.max()),
            "stop (most often)": int(stop.mode()[0]), "min": int(f.D.min()), "frames": len(f)}

display(pd.DataFrame([summary(d[d.b10 == GEAR_BYTE["D"]], "D"),
                      summary(r[r.b10 == GEAR_BYTE["R"]], "R")]).set_index("gear"))"""))

cells.append(md(r"""## 7. Pivot: rotating in place, in N

How the remote does it (RadioMaster TX16S):

* **left stick, left / right: which way to rotate** — left = rotate left, right = rotate right. Only this one
  axis is read (the rudder, CH4, "steering pivot" in the remote's table); the left stick's up / down does
  nothing, so a diagonal counts as plain left or right.
* **right stick, vertical: how fast**, like throttle: max, centre (stop), min (not used)

<img src="img/00_remote_controls.png" width="620">

Two recordings, gear N:

```
# 7a. direction: LEFT stick only, left (rotate left) -> centre -> right (rotate right) -> centre,
#     three times; right stick untouched
python3 uart_sniff.py --decode --changes --log logs/N_rotate.log

# 7b. speed: hold the LEFT stick left (rotate left); RIGHT stick max -> centre -> min -> centre, twice
python3 uart_sniff.py --decode --changes --log logs/N_rotate_speed.log
```"""))

cells.append(md(r"""### 7a. Direction: the left stick, left / right

**Recorded** (`logs/N_rotate.log`): gear N (D for the first 2.3 s); left stick left → centre → right → centre,
three times.

**Result:** rotation is **channel A, bytes 2–3**: **0** rotate left, **20000** no rotation, **40000** rotate
right; the same 40-counts-per-µs scale as every other channel.

The throttle channel D wandered during this recording (about ±4000 counts): the right stick was nudged while
the left one moved. The throttle stick has no centring spring, so it stays wherever it is pushed; that is the
stick, not the module."""))

cells.append(code(r"""FIELD_MAP += analyze_control("N_rotate.log", "rotate (CH4, left stick)", "rotate left", "rotate right",
                             "07_rotate_N.png", rest_name="no rotation")"""))

cells.append(md(r"""### 7b. Speed: the right stick, while rotating

**Recorded** (`logs/N_rotate_speed.log`): gear N; left stick held left (rotate left), right stick max → centre →
min → centre. The radio link dropped at 9.2 s (section 8), so one cycle was recorded, which is enough.

**Result:** in N the right stick does **not** drive the throttle bytes: it drives **channel B, bytes 4–5**:
**40000** max speed, **20000** stop, 0 at the unused min. That is the remote table's CH3 "throttle pivot". So
the same stick is the drive throttle (bytes 8–9) in D and R, and the rotation speed (bytes 4–5) in N.
Channel A sat at 0 throughout: rotate left, held."""))

cells.append(code(r"""FIELD_MAP += analyze_control("N_rotate_speed.log", "rotation speed (CH3, right stick in N)", "max speed",
                             "min (not used)", "07_rotate_speed_N.png", rest_name="stop", ignore=["A"])
if (LOGS / "N_rotate_speed.log").exists():
    rs = decode_log("N_rotate_speed.log")
    moving = rs[(rs.b12 == 0xFF) & ((rs.B - 20000).abs() > 2000)]
    if len(moving):
        print("while the speed moved, the other channels (median):",
              {c: int(moving[c].median()) for c in ("A", "C", "D")},
              "-> A = 0: rotate left held; D only nudged")"""))

cells.append(md(r"""## 8. Radio lost: the failsafe frame

During `logs/N_rotate_speed.log` the S.Bus input stopped at 9.2 s (back for 0.1 s at 15.8 s). The module did not
go quiet: it kept sending, 45 times a second, its neutral frame. Every channel at 20000, gear byte `0x00` (no
gear), byte 12 `0x00`. That makes byte 12 the **link flag**: `0xFF` while S.Bus arrives, `0x00` when it does not.
A Teensy replacing the module should do the same when its own input goes quiet."""))

cells.append(code(r"""raw = load(LOGS / "N_rotate_speed.log")
rs = decode_log("N_rotate_speed.log")
lost = rs.b12 != 0xFF
print(f"{int(lost.sum())} of {len(rs)} frames sent with the link lost; "
      f"identical to the no-S.Bus frame (section 2): {int((raw['raw'] == NO_SBUS).sum())}")
runs = []
for t, ok in zip(rs.t, ~lost):
    if not runs or runs[-1][1] != ok:
        runs.append((t, ok))
print("link: " + " -> ".join(f"{'ok' if ok else 'LOST'} ({t:.1f} s)" for t, ok in runs))

fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 4.2), sharex=True, gridspec_kw={"height_ratios": [1, 2]})
ax1.step(rs.t, rs.b12, where="post", color="tab:gray", lw=2, label="byte 12 (link)")
ax1.step(rs.t, rs.b10, where="post", color="tab:purple", lw=1.5, label="byte 10 (gear)")
ax1.set_yticks([0, 0x86, 0xFF], ["0x00", "0x86 N", "0xFF"])
ax1.legend(loc="center right", fontsize=8)
ax1.set_title("link and gear bytes")
for c, name in (("A", "A rotate"), ("B", "B rotation speed"), ("D", "D throttle")):
    ax2.plot(rs.t, rs[c], lw=1.4, label=name)
for t0, ok in runs:
    pass
ymin, ymax = -1500, 41500
ax2.fill_between(rs.t, ymin, ymax, where=lost, step="post", color="tab:red", alpha=0.1, label="radio lost")
ax2.set_ylim(ymin, ymax)
ax2.set_ylabel("channel value")
ax2.set_xlabel("time (s)")
ax2.legend(loc="upper right", fontsize=8, ncol=2)
fig.tight_layout()
fig.savefig(IMG / "08_radio_lost.png", bbox_inches="tight")
plt.show()"""))

cells.append(md(r"""## 9. Field map

Everything decoded so far, also saved as `uart_map.csv`."""))

cells.append(code(r'''field_map = pd.DataFrame(FIELD_MAP).set_index("field")
field_map.to_csv(HERE / "uart_map.csv")
field_map'''))

# ── 8. Builder ──────────────────────────────────────────────────────────────
cells.append(md(r"""## 10. Building a frame

What replaces the CH32V003: rotate, rotation speed, steering and throttle, the gear, the link flag, the
constant bytes, and both CRCs. To check it,
every captured frame is rebuilt from its decoded fields alone and compared byte for byte."""))

cells.append(code(r'''def build_frame(rotate=20000, rotate_speed=20000, steering=20000, throttle=20000, gear="N",
                b11=0x00, link=0xFF, b13=0xCD):
    """The 15 bytes the UGV controller expects. Every channel 0..40000 = 40 x (us - 1000):
    rotate 0 left / 20000 none / 40000 right; rotate_speed and throttle 20000 stop .. 40000 max;
    steering 0 left / 20000 centre / 40000 right. gear: "R" / "N" / "D", or the raw byte 10.
    link: 0xFF while the radio is up (0x00 in the failsafe frame)."""
    b10 = GEAR_BYTE[gear] if isinstance(gear, str) else gear
    payload = bytes([rotate >> 8, rotate & 0xFF, rotate_speed >> 8, rotate_speed & 0xFF,
                     steering >> 8, steering & 0xFF, throttle >> 8, throttle & 0xFF, b10, b11, link])
    head = bytes([0xDC, crc8(payload)]) + payload + bytes([b13])
    return head + bytes([crc8(head)])


total = same = 0
for path in sorted(LOGS.glob("*.log")):
    for p in load(path)["raw"]:
        d = decode(p)
        if d:
            total += 1
            same += build_frame(d["A"], d["B"], d["C"], d["D"], d["b10"], d["b11"], d["b12"], d["b13"]) == p
print(f"rebuilt {same} of {total} captured frames byte for byte")
print("failsafe (no S.Bus) frame rebuilt exactly:", build_frame(gear=0, link=0) == NO_SBUS)

examples = {
    "N, everything centred": build_frame(gear="N"),
    "D, everything centred": build_frame(gear="D"),
    "D, steering full left": build_frame(steering=0, gear="D"),
    "D, steering full right": build_frame(steering=40000, gear="D"),
    "D, half throttle": build_frame(throttle=30000, gear="D"),
    "D, max throttle": build_frame(throttle=40000, gear="D"),
    "R, everything centred": build_frame(gear="R"),
    "R, max throttle (full reverse)": build_frame(throttle=40000, gear="R"),
    "N, rotate left at max speed": build_frame(rotate=0, rotate_speed=40000, gear="N"),
    "N, rotate right at half speed": build_frame(rotate=40000, rotate_speed=30000, gear="N"),
    "radio lost (failsafe)": build_frame(gear=0, link=0),
}
display(pd.DataFrame([{"situation": k, "frame (hex)": v.hex(" ")} for k, v in examples.items()]).set_index("situation"))'''))

# ── 9. Open ─────────────────────────────────────────────────────────────────
cells.append(md(r"""## 11. Still open

Every byte of the frame now has a meaning. What is left does not stop a Teensy from replacing the module:

* **Aim up/down and aim L/R** (CH5, CH6): the four channels are rotate, rotation speed, steering and throttle,
  so aim is not in this frame. The turret must be driven some other way.
* **Byte 10, bits 7 and 1**: always set with the radio up, clear in the failsafe frame. Likely "link OK" again
  and a fixed bit; sending exactly `0x82` / `0x86` / `0x8A` is safe either way.
* **Bytes 11 and 13** (`0x00`, `0xCD`) never changed in any recording; send them as they are.
* **Who switches the right stick** between throttle (D, R) and rotation speed (N): the remote's mixer or the
  module. The UART frame is the same either way; the Teensy's S.Bus print would tell.
* **Stop is not exactly 20000** on the right stick (no centring spring). A Teensy can send exactly 20000."""))

nb["cells"] = cells
nb["metadata"]["kernelspec"] = {"name": "python3", "display_name": "Python 3", "language": "python"}
nbf.write(nb, "/home/irman/UGV/scripts/low_level_control/RE_UGV_UART/uart_reverse.ipynb")
print("written")
