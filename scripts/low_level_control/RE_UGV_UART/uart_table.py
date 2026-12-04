#!/usr/bin/env python3
"""A recording from uart_sniff.py --log -> which bytes moved, when, and between what values.

    python3 uart_table.py run.txt                    the table, on screen
    python3 uart_table.py run.txt --csv table.csv    ... and saved
    python3 uart_table.py run.txt --name steering    label the episodes in the CSV

The packet seen most often is "rest". An episode is a stretch of packets that
differ from rest; two stretches less than --join seconds apart are one episode
(a stick passing back through centre). Move one control per episode, and each
episode's row says which byte(s) that control drives: the rest value, the
lowest and highest seen, and the values in the order they came.

Also tries the usual checksums on the last bytes against every different packet
seen, which is what an emulator needs to build a packet the UGV will accept.
"""

from __future__ import annotations

import argparse
import csv
import sys
from collections import Counter


def load(path: str) -> list[tuple[float, bytes]]:
    out = []
    with open(path) as f:
        for line in f:
            parts = line.split()
            if len(parts) < 2:
                continue
            try:
                out.append((float(parts[0]), bytes(int(x, 16) for x in parts[1:])))
            except ValueError:
                continue
    return out


def episodes(pk: list[tuple[float, bytes]], rest: bytes, join: float) -> list[list[tuple[float, bytes]]]:
    eps: list[list[tuple[float, bytes]]] = []
    last_t = None
    for t, p in pk:
        if p == rest:
            continue
        if eps and last_t is not None and t - last_t <= join:
            eps[-1].append((t, p))
        else:
            eps.append([(t, p)])
        last_t = t
    return eps


def in_order(values: list[int]) -> list[int]:
    """The values as they came, repeats collapsed: 50 50 60 60 50 -> 50 60 50."""
    out: list[int] = []
    for v in values:
        if not out or out[-1] != v:
            out.append(v)
    return out


# ── checksums ───────────────────────────────────────────────────────────────
def crc8(data: bytes, poly: int, refl: bool) -> int:
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            if refl:
                c = (c >> 1) ^ poly if c & 1 else c >> 1
            else:
                c = ((c << 1) ^ poly) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def crc16_refl(data: bytes, init: int) -> int:  # poly 0x8005 reflected (MODBUS init FFFF, ARC init 0)
    c = init
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return c


def crc16_ccitt(data: bytes, init: int) -> int:  # poly 0x1021 (CCITT-FALSE init FFFF, XMODEM init 0)
    c = init
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c


CHECKS8 = {
    "sum": lambda d: sum(d) & 0xFF,
    "-sum (two's complement)": lambda d: -sum(d) & 0xFF,
    "~sum": lambda d: ~sum(d) & 0xFF,
    "xor": lambda d: _xor(d),
    "~xor": lambda d: ~_xor(d) & 0xFF,
    "CRC-8 (poly 07)": lambda d: crc8(d, 0x07, False),
    "CRC-8/MAXIM": lambda d: crc8(d, 0x8C, True),
    "CRC-8/DVB-S2": lambda d: crc8(d, 0xD5, False),
}
CHECKS16 = {  # name: (function, big_endian)
    "sum16 LE": (lambda d: sum(d) & 0xFFFF, False),
    "sum16 BE": (lambda d: sum(d) & 0xFFFF, True),
    "0xFFFF-sum LE": (lambda d: (0xFFFF - sum(d)) & 0xFFFF, False),
    "CRC-16/MODBUS": (lambda d: crc16_refl(d, 0xFFFF), False),
    "CRC-16/MODBUS BE": (lambda d: crc16_refl(d, 0xFFFF), True),
    "CRC-16/ARC": (lambda d: crc16_refl(d, 0x0000), False),
    "CRC-16/CCITT-FALSE": (lambda d: crc16_ccitt(d, 0xFFFF), True),
    "CRC-16/CCITT-FALSE LE": (lambda d: crc16_ccitt(d, 0xFFFF), False),
    "CRC-16/XMODEM": (lambda d: crc16_ccitt(d, 0x0000), True),
}


def _xor(d: bytes) -> int:
    x = 0
    for b in d:
        x ^= b
    return x


def find_checksums(pkts: list[bytes]) -> list[str]:
    n = len(pkts[0])
    hits = []
    for pos in range(n - 1, max(n - 4, 0), -1):
        if len({p[pos] for p in pkts}) < 2:
            continue
        for start in range(0, 4):
            for name, fn in CHECKS8.items():
                if start < pos and all(fn(p[start:pos]) == p[pos] for p in pkts):
                    hits.append(f"byte {pos} = {name} of bytes {start}..{pos - 1}")
    for pos in range(n - 2, max(n - 5, 0), -1):
        if len({p[pos:pos + 2] for p in pkts}) < 2:
            continue
        for start in range(0, 4):
            for name, (fn, be) in CHECKS16.items():
                if start >= pos:
                    continue
                ok = True
                for p in pkts:
                    v = fn(p[start:pos])
                    want = (p[pos] << 8 | p[pos + 1]) if be else (p[pos + 1] << 8 | p[pos])
                    if v != want:
                        ok = False
                        break
                if ok:
                    hits.append(f"bytes {pos},{pos + 1} = {name} of bytes {start}..{pos - 1}")
    return hits


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("log")
    ap.add_argument("--join", type=float, default=1.0, help="s: closer than this is one episode")
    ap.add_argument("--csv", help="save the table here")
    ap.add_argument("--name", default="", help="label for the episodes in the CSV")
    args = ap.parse_args()

    pk = load(args.log)
    if not pk:
        sys.exit(f"{args.log}: no packets")
    counts = Counter(p for _, p in pk)
    rest = counts.most_common(1)[0][0]
    lens = Counter(len(p) for _, p in pk)
    print(f"{len(pk)} packets over {pk[-1][0] - pk[0][0]:.1f} s, {len(counts)} different, lengths {dict(lens)}")
    print(f"rest ({counts[rest]}x): {rest.hex(' ').upper()}")
    print("        " + " ".join(f"{i:>2d}" for i in range(len(rest))) + "   <- byte number")

    rows = []
    eps = episodes(pk, rest, args.join)
    if not eps:
        print("\nnothing moved: every packet is the rest packet")
    for k, ep in enumerate(eps, 1):
        t0, t1 = ep[0][0], ep[-1][0]
        same_len = [p for _, p in ep if len(p) == len(rest)]
        changed = sorted({i for p in same_len for i in range(len(rest)) if p[i] != rest[i]})
        odd = len(ep) - len(same_len)
        print(f"\nepisode {k}: {t0:.2f} .. {t1:.2f} s, {len(ep)} packets"
              + (f" ({odd} of another length)" if odd else ""))
        for i in changed:
            vals = [p[i] for p in same_len]
            seq = in_order(vals)
            shown = " ".join(f"{v}" for v in seq[:24]) + (" ..." if len(seq) > 24 else "")
            print(f"  byte {i:2d}: rest {rest[i]:3d} (0x{rest[i]:02X})  min {min(vals):3d}  max {max(vals):3d}"
                  f"  in order: {shown}")
            rows.append({"name": args.name, "episode": k, "t_start": f"{t0:.2f}", "t_end": f"{t1:.2f}",
                         "byte": i, "rest": rest[i], "min": min(vals), "max": max(vals),
                         "values_in_order": " ".join(map(str, seq))})
        if not changed:
            print("  (only packets of another length)")

    diff = [p for p in counts if len(p) == len(rest)]
    if len(diff) >= 3:
        hits = find_checksums(diff)
        print(f"\nchecksum, tried on {len(diff)} different packets:")
        for h in hits or ["none of sum / xor / CRC-8 / CRC-16 fits the last bytes"]:
            print("  " + h)
    else:
        print(f"\nchecksum: needs 3+ different packets, have {len(diff)} (move something)")

    if args.csv and rows:
        with open(args.csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print(f"\nsaved {len(rows)} rows to {args.csv}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
