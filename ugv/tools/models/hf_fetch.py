#!/usr/bin/env python3
"""Download a Hugging Face model over a bad link, into the normal HF cache.

    python3 ugv/tools/models/hf_fetch.py facebook/sam3.1
    python3 ugv/tools/models/hf_fetch.py nvidia/Cosmos-Reason2-8B --connections 12
    python3 ugv/tools/models/hf_fetch.py facebook/sam3 sam3.pt config.json

Why not `hf download`: on the vehicle's 4G link (~0.5 MB/s, measured, and each
connection capped near 0.2 MB/s) it died on a 3.5 GB checkpoint with

    CAS Client Error: Format error: I/O error: error decoding response body

after the link dropped once, and kept nothing. This one

  * splits each large file into byte ranges fetched in parallel — with a
    per-connection cap, N connections is ~N times faster until the link fills;
  * RESUMES: every range is a file on disk, and a retry asks only for what is
    missing, whether the failure was a dropped TCP stream or a reboot;
  * re-resolves the signed CDN URL when it expires (403);
  * verifies SHA-256 against the repository's LFS pointer before anything is
    allowed into the cache;
  * writes the standard cache layout (blobs/, snapshots/<commit>/, refs/), so
    SAM 3, transformers and vLLM find the files with HF_HUB_OFFLINE=1.

Standard library only. Token: $HF_TOKEN, else $HF_HOME/token (`hf auth login`).
"""

from __future__ import annotations

import argparse
import glob
import hashlib
import json
import os
import shutil
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

API = "https://huggingface.co"
CHUNK = 1 << 20
BIG = 64 << 20          # files above this are split into ranges


def hf_home() -> str:
    return os.environ.get("HF_HOME", os.path.join(os.path.expanduser("~"), ".cache", "huggingface"))


def token() -> str:
    t = os.environ.get("HF_TOKEN", "").strip()
    if t:
        return t
    p = os.path.join(hf_home(), "token")
    return open(p).read().strip() if os.path.exists(p) else ""


def _req(url: str, tok: str, method: str = "GET", headers=None):
    h = {"User-Agent": "ugv-hf-fetch/1.0"}
    if tok and urllib.parse.urlparse(url).netloc.endswith("huggingface.co"):
        h["Authorization"] = f"Bearer {tok}"
    h.update(headers or {})
    return urllib.request.Request(url, method=method, headers=h)


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *a, **k):
        return None


def resolve(repo: str, rev: str, path: str, tok: str) -> dict:
    """HEAD the resolve URL without following: commit, etag, size, CDN URL."""
    url = f"{API}/{repo}/resolve/{rev}/{urllib.parse.quote(path)}"
    opener = urllib.request.build_opener(_NoRedirect)
    try:
        resp = opener.open(_req(url, tok, "HEAD"), timeout=60)
        hdr, location = resp.headers, url
    except urllib.error.HTTPError as e:
        if e.code in (301, 302, 303, 307, 308):
            hdr, location = e.headers, urllib.parse.urljoin(url, e.headers["Location"])
        elif e.code in (401, 403):
            raise SystemExit(f"{repo}: HTTP {e.code}. The repository is gated: accept its licence at "
                             f"{API}/{repo} while logged in, and check the token.")
        else:
            raise
    etag = (hdr.get("X-Linked-Etag") or hdr.get("ETag") or "").strip('"').removeprefix("W/").strip('"')
    size = int(hdr.get("X-Linked-Size") or hdr.get("Content-Length") or 0)
    return {"commit": hdr.get("X-Repo-Commit", ""), "etag": etag, "size": size,
            "url": location, "lfs": bool(hdr.get("X-Linked-Etag"))}


def list_files(repo: str, rev: str, tok: str) -> list:
    url = f"{API}/api/models/{repo}/tree/{rev}?recursive=1"
    with urllib.request.urlopen(_req(url, tok), timeout=60) as r:
        return [e["path"] for e in json.load(r) if e.get("type") == "file"]


def _fetch_range(url_box: dict, start: int, end: int, part: str, tok: str, stop: threading.Event,
                 progress: dict, lock: threading.Lock, refresh) -> None:
    """[start, end] inclusive into `part`, resuming from its current length."""
    attempt = 0
    while not stop.is_set():
        have = os.path.getsize(part) if os.path.exists(part) else 0
        if start + have > end:
            return
        try:
            req = _req(url_box["url"], tok, headers={"Range": f"bytes={start + have}-{end}"})
            with urllib.request.urlopen(req, timeout=60) as r, open(part, "ab") as f:
                if r.status != 206:
                    raise IOError(f"server ignored the range (HTTP {r.status})")
                while not stop.is_set():
                    b = r.read(CHUNK)
                    if not b:
                        break
                    f.write(b)
                    with lock:
                        progress["done"] += len(b)
            attempt = 0
        except urllib.error.HTTPError as e:
            if e.code in (403, 410):          # signed URL expired
                try:
                    refresh()
                except Exception:             # link down mid-refresh: retry later,
                    pass                      # never let it kill this thread
            attempt += 1
            time.sleep(min(60, 2 ** min(attempt, 6)))
        except Exception:                      # dropped link, timeout, reset
            attempt += 1
            time.sleep(min(60, 2 ** min(attempt, 6)))


def download(repo: str, rev: str, path: str, connections: int, tok: str) -> str:
    info = resolve(repo, rev, path, tok)
    root = os.path.join(hf_home(), "hub", "models--" + repo.replace("/", "--"))
    blobs = os.path.join(root, "blobs")
    snap = os.path.join(root, "snapshots", info["commit"])
    os.makedirs(blobs, exist_ok=True)
    os.makedirs(os.path.dirname(os.path.join(snap, path)) or snap, exist_ok=True)
    os.makedirs(os.path.join(root, "refs"), exist_ok=True)
    with open(os.path.join(root, "refs", rev), "w") as f:
        f.write(info["commit"])

    blob = os.path.join(blobs, info["etag"])
    link = os.path.join(snap, path)
    if os.path.exists(blob) and os.path.getsize(blob) == info["size"]:
        _link(blob, link)
        print(f"  {path}: cached")
        return link

    size = info["size"]
    n = max(1, min(connections, size // BIG + 1)) if size > BIG else 1
    bounds = [(i * size // n, (i + 1) * size // n - 1) for i in range(n)]
    # The split count is IN the name. Parts from a run with a different number of
    # connections cover different byte ranges, and appending to one corrupts the
    # file — which cost a full 3.5 GB download once (caught by the SHA-256, but
    # caught at the end). Such parts are started over, and so is any part longer
    # than its own range.
    parts = [f"{blob}.incomplete.{i}of{n}" for i in range(n)]
    for stale in glob.glob(glob.escape(blob) + ".incomplete.*"):
        if stale not in parts:
            os.remove(stale)
    for (s, e), p in zip(bounds, parts):
        if os.path.exists(p) and os.path.getsize(p) > e - s + 1:
            os.remove(p)
    url_box = {"url": info["url"]}
    lock = threading.Lock()

    def refresh():
        with lock:
            url_box["url"] = resolve(repo, rev, path, tok)["url"]

    done0 = sum(os.path.getsize(p) for p in parts if os.path.exists(p))
    progress = {"done": done0}
    stop = threading.Event()
    threads = [threading.Thread(target=_fetch_range, daemon=True,
                                args=(url_box, s, e, p, tok, stop, progress, lock, refresh))
               for (s, e), p in zip(bounds, parts)]
    for t in threads:
        t.start()
    t0, last = time.monotonic(), done0
    try:
        while any(t.is_alive() for t in threads):
            time.sleep(5)
            with lock:
                done = progress["done"]
            rate = (done - done0) / max(1e-3, time.monotonic() - t0)
            eta = (size - done) / rate if rate > 0 else float("inf")
            print(f"  {path}: {done / 1e9:6.2f}/{size / 1e9:.2f} GB  {rate / 1e6:5.2f} MB/s  "
                  f"{n} conn  eta {eta / 60:5.0f} min", flush=True)
            last = done
    except KeyboardInterrupt:
        stop.set()
        raise SystemExit("interrupted — run the same command again to resume")
    del last

    tmp = blob + ".incomplete"
    with open(tmp, "wb") as out:
        for p in parts:
            with open(p, "rb") as f:
                shutil.copyfileobj(f, out, 16 * CHUNK)
    if os.path.getsize(tmp) != size:
        raise SystemExit(f"{path}: size {os.path.getsize(tmp)} != {size}; parts kept, rerun to resume")
    if info["lfs"]:
        h = hashlib.sha256()
        with open(tmp, "rb") as f:
            for b in iter(lambda: f.read(16 * CHUNK), b""):
                h.update(b)
        if h.hexdigest() != info["etag"]:
            os.remove(tmp)
            for p in parts:
                os.remove(p)
            raise SystemExit(f"{path}: SHA-256 mismatch — discarded; rerun to download again")
    os.replace(tmp, blob)
    for p in parts:
        if os.path.exists(p):
            os.remove(p)
    _link(blob, link)
    print(f"  {path}: ok ({size / 1e9:.2f} GB{', sha256 verified' if info['lfs'] else ''})")
    return link


def _link(blob: str, link: str) -> None:
    rel = os.path.relpath(blob, os.path.dirname(link))
    if os.path.islink(link) or os.path.exists(link):
        os.remove(link)
    os.symlink(rel, link)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("repo")
    ap.add_argument("files", nargs="*", help="default: every file in the repository")
    ap.add_argument("--revision", default="main")
    ap.add_argument("--connections", type=int, default=8)
    args = ap.parse_args()
    tok = token()
    files = args.files or list_files(args.repo, args.revision, tok)
    # Small files first: a config that fails to download says so in a second,
    # not after the checkpoint has taken an hour.
    files.sort(key=lambda f: (f.endswith((".pt", ".safetensors", ".bin", ".gguf")), f))
    print(f"{args.repo}@{args.revision}: {len(files)} files -> {hf_home()}/hub")
    for f in files:
        download(args.repo, args.revision, f, args.connections, tok)
    return 0


if __name__ == "__main__":
    sys.exit(main())
