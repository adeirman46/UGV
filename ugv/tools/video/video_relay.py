#!/usr/bin/env python3
"""The IP cameras' own H.264, relayed untouched to the phone over WebRTC: MediaMTX's config, from the camera files.

    python3 ugv/tools/video/video_relay.py --write ~/.cache/ugv/mediamtx/mediamtx.yml
    python3 ugv/tools/video/video_relay.py --check          each camera: which stream, its codec (no logins shown)

scripts/run/module/video_relay.sh runs this, then MediaMTX with what it wrote; autonomy.sh starts that.

Why: the console gets a camera as JPEG over rosbridge (ipcam_node.py): a whole picture each frame (~50 kB on the
wire), on the same TCP connection as the sticks, 10 frames a second at most. The cameras already send H.264, which
carries mostly what changed; MediaMTX passes it on as it is (no decoding here, no re-encoding) over WebRTC (UDP, its
own connection), and the phone's hardware decoder plays it. The APK and a phone's browser play H.264 over WebRTC;
the desktop console (Qt WebEngine: VP8 / VP9 / AV1 only) keeps the JPEG.

The cameras: ugv_camera/config/ipcams.yaml, then ipcams.local.yaml beside it (the logins, not in git), key by key, as
ipcams.launch.py reads them. A camera with `url` is relayed from that URL (the Dahua cameras: their substream,
subtype=1). A camera with only `host` is asked over ONVIF for its streams, and the smallest one that really is H.264
on the wire is relayed: the zoom camera's substream is H.265 whatever ONVIF says (SDP, 2026-12-10), so its 1280x720
main stream it is. A camera that sends no H.264 is left out, with a warning: the console shows it as JPEG.

Each WebRTC path is the camera's name (cctv, rear, zoom): http://<vehicle>:8889/<name>/whep. A camera is opened only
while someone watches it, and closed 15 s after the last one leaves.

The drones too (2026-12-15, the console's DRONE mode): drone1 and drone2, from the drone link (drone_link.sh: the drone
ground station encodes each drone's H.265 again as H.264 on the GPU, rtsp://127.0.0.1:8660/droneN), on demand the
same way. Always in the config: MediaMTX starts even with no camera reachable, and a drone link not running costs
nothing until somebody asks for a drone (then that one fails after DRONE_TIMEOUT and the console shows JPEGs). Anyone who reaches port 8889 may watch (like
rosbridge's 9090); only this machine may publish or use the API (127.0.0.1:9997).
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import json
import os
import re
import socket
import sys
import time
import urllib.parse

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
CONFIG = os.path.join(REPO, "ugv/src/high_level/sensing/ugv_camera/config")
sys.path.insert(0, os.path.join(REPO, "ugv/tools/zoom_camera"))

WEBRTC_PORT = 8889      # HTTP: the WHEP sign-in (the console's fetch)
RTSP_LOCAL = "127.0.0.1:8654"
API_URL = "http://127.0.0.1:9997"
DRONES = {f"drone{n}": f"rtsp://127.0.0.1:8660/drone{n}" for n in (1, 2)}   # drone_link.sh (pindad_gcs --serve)
DRONE_TIMEOUT = "6s"
MEDIA_PORT = 8189       # the video itself: UDP, and TCP when UDP does not get through
API = "127.0.0.1:9997"


def mask(url: str) -> str:
    return re.sub(r"//[^@/]*@", "//***@", url)


def load_cameras() -> dict:
    cams = {}
    for name in ("ipcams.yaml", "ipcams.local.yaml"):
        path = os.path.join(CONFIG, name)
        if os.path.isfile(path):
            with open(path) as f:
                for cam, conf in ((yaml.safe_load(f) or {}).get("cameras") or {}).items():
                    cams.setdefault(cam, {}).update(conf or {})
    return cams


# ── one RTSP DESCRIBE: what the stream really carries ──────────────────────────────────────────────

def _md5(s: str) -> str:
    return hashlib.md5(s.encode()).hexdigest()


def _auth(offers, user, password, uri) -> str:
    for o in offers:
        if o[:6].lower() == "digest":
            f = {k.lower(): a or b for k, a, b in re.findall(r'(\w+)\s*=\s*(?:"([^"]*)"|([^,\s]*))', o[6:])}
            realm, nonce = f.get("realm", ""), f.get("nonce", "")
            qop = "auth" if "auth" in [q.strip() for q in f.get("qop", "").split(",")] else ""
            ha1, ha2 = _md5(f"{user}:{realm}:{password}"), _md5(f"DESCRIBE:{uri}")
            if qop:
                cnonce = os.urandom(8).hex()
                resp = _md5(f"{ha1}:{nonce}:00000001:{cnonce}:auth:{ha2}")
                out = (f'Digest username="{user}", realm="{realm}", nonce="{nonce}", uri="{uri}", response="{resp}", '
                       f'qop=auth, nc=00000001, cnonce="{cnonce}"')
            else:
                out = (f'Digest username="{user}", realm="{realm}", nonce="{nonce}", uri="{uri}", '
                       f'response="{_md5(f"{ha1}:{nonce}:{ha2}")}"')
            return out + (f', opaque="{f["opaque"]}"' if f.get("opaque") else "")
    return "Basic " + base64.b64encode(f"{user}:{password}".encode()).decode()


def _describe(sock, uri, cseq, auth=""):
    req = (f"DESCRIBE {uri} RTSP/1.0\r\nCSeq: {cseq}\r\nAccept: application/sdp\r\nUser-Agent: ugv-video-relay\r\n"
           + (f"Authorization: {auth}\r\n" if auth else "") + "\r\n")
    sock.sendall(req.encode())
    data = b""
    while b"\r\n\r\n" not in data:
        chunk = sock.recv(4096)
        if not chunk or len(data) > 65536:
            raise RuntimeError("the camera closed the RTSP connection")
        data += chunk
    head, _, body = data.partition(b"\r\n\r\n")
    lines = head.decode("latin-1").split("\r\n")
    hdr = [(k.strip().lower(), v.strip()) for k, _, v in (h.partition(":") for h in lines[1:])]
    n = next((int(v) for k, v in hdr if k == "content-length" and v.isdigit()), 0)
    while len(body) < n:
        chunk = sock.recv(4096)
        if not chunk:
            break
        body += chunk
    return int(lines[0].split()[1]), [v for k, v in hdr if k == "www-authenticate"], body.decode("latin-1")


def codec(url: str, timeout: float = 5.0) -> str:
    """The video codec the stream's SDP names (H264, H265, ...): one DESCRIBE, two with the login."""
    u = urllib.parse.urlsplit(url)
    user, password = urllib.parse.unquote(u.username or ""), urllib.parse.unquote(u.password or "")
    uri = urllib.parse.urlunsplit((u.scheme, u.netloc.rsplit("@", 1)[-1], u.path or "/", u.query, ""))
    with socket.create_connection((u.hostname, u.port or 554), timeout=timeout) as s:
        s.settimeout(timeout)
        status, offers, body = _describe(s, uri, 1)
        if status == 401:
            status, _, body = _describe(s, uri, 2, _auth(offers, user, password, uri))
    if status == 401:
        raise RuntimeError("login refused (ipcams.local.yaml)")
    if status != 200:
        raise RuntimeError(f"RTSP {status}")
    video = body.split("m=video", 1)[1] if "m=video" in body else ""
    m = re.search(r"a=rtpmap:\d+\s+([A-Za-z0-9-]+)/", video)
    return m.group(1).upper() if m else "?"


def onvif_h264(conf: dict, log) -> str:
    """The smallest of the camera's ONVIF streams that is H.264 on the wire, with the login in it; '' if none."""
    import onvif_cam
    kw = {k: conf[k] for k in ("user", "password") if conf.get(k)}
    port = int(conf.get("onvif_port") or 0) or None
    cam = onvif_cam.OnvifCamera.connect(conf["host"], port=port, **kw)
    found = []
    for i, p in enumerate(cam.profiles()):
        try:
            url = cam.stream_uri(i, credentials=True)
            c = codec(url)
        except Exception as e:  # one profile that fails is not the camera failing
            log(f"  profile {p.token}: {e}")
            continue
        log(f"  profile {p.token}: {p.width}x{p.height} {p.fps:g} fps, {c} on the wire (ONVIF says {p.encoding})")
        if c == "H264":
            found.append((p.width * p.height or 1 << 30, url))
    return min(found)[1] if found else ""


def stream_for(name: str, conf: dict, log) -> str:
    if conf.get("url"):
        c = codec(conf["url"])
        log(f"{name}: {mask(conf['url'])}: {c}")
        if c != "H264":
            log(f"{name}: not H.264 ({c}): left out (the console shows it as JPEG)")
            return ""
        return conf["url"]
    if conf.get("host"):
        log(f"{name}: {conf['host']} over ONVIF")
        try:
            url = onvif_h264(conf, log)
        except Exception as e:      # its ONVIF is slow to answer now and then (the zoom camera, 2026-12-10)
            log(f"  {type(e).__name__}: {str(e)[:120]}; once more")
            time.sleep(2.0)
            url = onvif_h264(conf, log)
        if not url:
            log(f"{name}: no H.264 stream: left out (the console shows it as JPEG)")
        return url
    return ""


def config(paths: dict) -> dict:
    """MediaMTX's config (JSON is YAML): WebRTC out, nothing else open to the network."""
    return {
        "logLevel": "info", "logDestinations": ["stdout"],
        "readTimeout": "10s", "writeTimeout": "10s",
        "authMethod": "internal",
        "authInternalUsers": [
            {"user": "any", "pass": "", "ips": [], "permissions": [{"action": "read", "path": ""}]},
            {"user": "any", "pass": "", "ips": ["127.0.0.1", "::1"],
             "permissions": [{"action": "publish", "path": ""}, {"action": "api"}, {"action": "metrics"}]},
        ],
        "api": True, "apiAddress": API,
        "metrics": False, "pprof": False, "playback": False,
        # for a local look (ffplay rtsp://127.0.0.1:8654/cctv). Not 8554: the drone windows' and the drone link's own
        # RTSP take that one, and on 2026-12-17 the drone link started first after a reboot: MediaMTX could not bind
        # it and did not run at all (the phone fell back to JPEG: "very laggy").
        "rtsp": True, "rtspTransports": ["tcp"], "rtspAddress": RTSP_LOCAL,
        "rtmp": False, "hls": False, "srt": False, "moq": False,
        "webrtc": True, "webrtcAddress": f":{WEBRTC_PORT}", "webrtcEncryption": False,
        "webrtcAllowOrigins": ["*"],
        "webrtcLocalUDPAddress": f":{MEDIA_PORT}", "webrtcLocalTCPAddress": f":{MEDIA_PORT}",
        "webrtcIPsFromInterfaces": True,     # the Tailscale address among them: the phone's way in
        "paths": {name: {"source": url, "rtspTransport": "tcp", "sourceOnDemand": True,
                         "sourceOnDemandStartTimeout": DRONE_TIMEOUT if name in DRONES else "10s",
                         "sourceOnDemandCloseAfter": "15s"}
                  for name, url in dict(paths, **DRONES).items()},
    }


def add_missing() -> int:
    """A camera left out when MediaMTX started (off, not on the network yet) is added once it answers: through
    MediaMTX's API, so the cameras already watched are not interrupted. video_relay.sh runs this every minute."""
    import urllib.request
    try:
        with urllib.request.urlopen(API_URL + "/v3/config/paths/list", timeout=3) as r:
            have = {p["name"] for p in json.load(r).get("items", [])}
    except Exception as e:  # MediaMTX not up (yet): nothing to add to
        print(f"MediaMTX API: {e}", flush=True)
        return 1
    added = []
    for name, conf in load_cameras().items():
        if name in have:
            continue
        try:
            url = stream_for(name, conf, lambda m: None)
        except Exception:
            continue
        if not url:
            continue
        body = json.dumps({"source": url, "rtspTransport": "tcp", "sourceOnDemand": True,
                           "sourceOnDemandStartTimeout": "10s", "sourceOnDemandCloseAfter": "15s"}).encode()
        req = urllib.request.Request(f"{API_URL}/v3/config/paths/add/{name}", data=body, method="POST",
                                     headers={"Content-Type": "application/json"})
        try:
            urllib.request.urlopen(req, timeout=3).close()
            added.append(name)
        except Exception as e:
            print(f"{name}: could not add it: {e}", flush=True)
    if added:
        print(f"relayed now too: {', '.join(added)} (they answer again)", flush=True)
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--write", metavar="FILE", help="write MediaMTX's config here (mode 600: it holds the logins)")
    ap.add_argument("--check", action="store_true", help="only say which stream each camera would relay")
    ap.add_argument("--add-missing", action="store_true",
                    help="to the MediaMTX running now (its API): the cameras it does not have yet that answer now")
    a = ap.parse_args()
    if a.add_missing:
        return add_missing()
    if not (a.write or a.check):
        ap.error("--write FILE or --check")
    log = lambda m: print(m, flush=True)  # noqa: E731
    paths = {}
    for name, conf in load_cameras().items():
        try:
            url = stream_for(name, conf, log)
        except Exception as e:
            log(f"{name}: left out: {type(e).__name__}: {e}")
            continue
        if url:
            paths[name] = url
    log(f"relayed: {', '.join(sorted(paths)) or 'no camera'}, and the drones ({', '.join(DRONES)}, from drone_link.sh)"
        f"  ->  http://<this machine>:{WEBRTC_PORT}/<name>/whep")
    if a.write:
        os.makedirs(os.path.dirname(os.path.abspath(a.write)), mode=0o700, exist_ok=True)
        fd = os.open(a.write, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with os.fdopen(fd, "w") as f:
            json.dump(config(paths), f, indent=1)
            f.write("\n")
        os.chmod(a.write, 0o600)
    return 0     # the drones are always there: MediaMTX runs for them even with no camera reachable


if __name__ == "__main__":
    sys.exit(main())
