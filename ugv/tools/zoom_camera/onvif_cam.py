#!/usr/bin/env python3
"""The 36x zoom IP camera ("NetworkAI zoom camera", 4.7-94 mm) over ONVIF:
find it, zoom it, focus it, send it to presets, get its stream URL.

    onvif_cam.py discover                   who answers WS-Discovery, on every wired port
    onvif_cam.py info                       model, firmware, profiles, stream URLs, zoom ranges
    onvif_cam.py status                     zoom position (0 wide .. 1 tele) and whether it moves
    onvif_cam.py zoom in [--speed 0.5] [--for 1.0]
    onvif_cam.py zoom out
    onvif_cam.py zoom to 0.4                absolute: 0 = 4.7 mm (wide) .. 1 = 94 mm (36x)
    onvif_cam.py zoom stop
    onvif_cam.py focus near|far [--speed 0.5] [--for 0.5]
    onvif_cam.py focus auto|manual          the camera's AutoFocusMode
    onvif_cam.py preset list
    onvif_cam.py preset set NAME            store where the zoom is now
    onvif_cam.py preset goto NAME|TOKEN
    onvif_cam.py preset remove NAME|TOKEN
    onvif_cam.py uri [--profile 1]          the RTSP URL, with credentials, for ffplay/VLC/OpenCV
    onvif_cam.py snapshot out.jpg

Connection (every command): --host, --port, --user, --password, or the
environment ZOOM_CAM_IP, ZOOM_CAM_ONVIF_PORT, ZOOM_CAM_USER, ZOOM_CAM_PASSWORD.
With none given it tries the vehicle's zoom camera, 192.168.8.162, then the
manual's defaults, 192.168.1.10 and 192.168.1.161 (each only when this machine
is on its network); user admin, password 123456 then empty ("123456 or none").
On the vehicle the operator console drives it: ugv_camera's ipcam_node.py
(ipcams.sh), with zoom_control.py.

As a library (what zoom_camera_view.py does):

    from onvif_cam import OnvifCamera
    cam = OnvifCamera.connect()              # or connect("192.168.1.10", password="123456")
    cam.zoom_continuous(+0.5); time.sleep(1.0); cam.stop()
    cam.zoom_absolute(0.25)
    print(cam.status().zoom)

Standard library only. No zeep, no onvif-zeep, no requests: it runs on the
host's bare python3 and over ssh, and nothing has to be installed first. The
camera speaks plain SOAP 1.2 over HTTP; the handful of calls used here are
written out below, with WS-Security UsernameToken (PasswordDigest) in every
request and HTTP Digest/Basic answered when the camera asks for it instead.

Two things cheap ONVIF cameras do that this handles:
  * A clock that restarts at 1970 or 2000 with no NTP on an isolated network.
    WS-Security tokens carry a timestamp, and a camera that checks it rejects
    every request with "NotAuthorized" as if the password were wrong. The
    camera's own clock is read first (unauthenticated) and tokens are stamped
    in ITS time.
  * Service addresses with the wrong host in them (its old IP, or 0.0.0.0).
    Every address the camera hands back is pointed at the host we reached it
    on; the port and path are kept.

Note: the box camera has zoom and focus, no pan or tilt.
"""

from __future__ import annotations

import argparse
import base64
import datetime as dt
import hashlib
import os
import re
import select
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request
import uuid
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from threading import RLock
from urllib.parse import quote, unquote, urlsplit, urlunsplit

# ── Defaults: the camera's leaflet ──────────────────────────────────────────
DEFAULT_HOSTS = ("192.168.8.162", "192.168.1.10", "192.168.1.161")   # the vehicle's, then the manual's two
DEFAULT_USER = "admin"
DEFAULT_PASSWORDS = ("123456", "")            # "Password: 123456 or none"
# Where ONVIF lives on cameras like this one. 80 is the web UI's port and the
# usual answer; 8899 is the Xiongmai/HiSilicon firmware's; the rest are seen
# on other OEM boards.
ONVIF_PORTS = (80, 8899, 8000, 2020, 8080, 5000, 10080, 888)
DEVICE_PATH = "/onvif/device_service"

NS = {
    "s": "http://www.w3.org/2003/05/soap-envelope",
    "tds": "http://www.onvif.org/ver10/device/wsdl",
    "trt": "http://www.onvif.org/ver10/media/wsdl",
    "tptz": "http://www.onvif.org/ver20/ptz/wsdl",
    "timg": "http://www.onvif.org/ver20/imaging/wsdl",
    "tt": "http://www.onvif.org/ver10/schema",
    "wsse": "http://docs.oasis-open.org/wss/2004/01/oasis-200401-wss-wssecurity-secext-1.0.xsd",
    "wsu": "http://docs.oasis-open.org/wss/2004/01/oasis-200401-wss-wssecurity-utility-1.0.xsd",
    "wsa": "http://schemas.xmlsoap.org/ws/2004/08/addressing",
    "wsd": "http://schemas.xmlsoap.org/ws/2005/04/discovery",
    "dn": "http://www.onvif.org/ver10/network/wsdl",
}
for _p, _u in NS.items():
    ET.register_namespace(_p, _u)

_PW_DIGEST = ("http://docs.oasis-open.org/wss/2004/01/"
              "oasis-200401-wss-username-token-profile-1.0#PasswordDigest")
_B64 = ("http://docs.oasis-open.org/wss/2004/01/"
        "oasis-200401-wss-soap-message-security-1.0#Base64Binary")


# ── Errors ──────────────────────────────────────────────────────────────────
class OnvifError(Exception):
    """Anything the camera refused or could not do."""


class Unreachable(OnvifError):
    """No HTTP answer at all: cable, address, port."""


class AuthError(OnvifError):
    """The camera answered, and said no to these credentials."""


class Unsupported(OnvifError):
    """The camera has no such service, or this profile cannot do it."""


class SoapFault(OnvifError):
    def __init__(self, code: str, reason: str, http_status: int = 500) -> None:
        super().__init__(f"{reason or 'SOAP fault'} [{code}]")
        self.code, self.reason, self.http_status = code, reason, http_status


# ── Small pieces ────────────────────────────────────────────────────────────
def _x(s) -> str:
    """Escape text for an XML body."""
    return (str(s).replace("&", "&amp;").replace("<", "&lt;")
            .replace(">", "&gt;").replace('"', "&quot;"))


def _num(v: float) -> str:
    """A float as ONVIF wants it: plain decimal, no exponent."""
    return f"{v:.6f}".rstrip("0").rstrip(".") if v else "0"


def _duration(seconds: float) -> str:
    """xs:duration for a PTZ timeout: PT2S, PT0.5S."""
    return f"PT{_num(max(0.1, seconds))}S"


def _text(el, path: str, default: str = "") -> str:
    if el is None:
        return default
    found = el.find(path, NS)
    return found.text.strip() if found is not None and found.text else default


def _float(s: str, default: float) -> float:
    try:
        return float(s)
    except (TypeError, ValueError):
        return default


def wsse_header(user: str, password: str, now: dt.datetime | None = None, nonce: bytes | None = None) -> str:
    """The WS-Security UsernameToken every ONVIF request carries.

    PasswordDigest = Base64(SHA1(nonce + created + password)), the nonce raw
    bytes and the other two UTF-8. `now` is the CAMERA's time, not ours."""
    now = now or dt.datetime.now(dt.timezone.utc)
    nonce = nonce if nonce is not None else os.urandom(16)
    created = now.astimezone(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    digest = base64.b64encode(hashlib.sha1(nonce + created.encode() + password.encode()).digest()).decode()
    return (f'<wsse:Security s:mustUnderstand="1" xmlns:wsse="{NS["wsse"]}" xmlns:wsu="{NS["wsu"]}">'
            f"<wsse:UsernameToken><wsse:Username>{_x(user)}</wsse:Username>"
            f'<wsse:Password Type="{_PW_DIGEST}">{digest}</wsse:Password>'
            f'<wsse:Nonce EncodingType="{_B64}">{base64.b64encode(nonce).decode()}</wsse:Nonce>'
            f"<wsu:Created>{created}</wsu:Created></wsse:UsernameToken></wsse:Security>")


def envelope(body: str, header: str = "") -> bytes:
    ns = " ".join(f'xmlns:{p}="{NS[p]}"' for p in ("s", "tds", "trt", "tptz", "timg", "tt"))
    return (f'<?xml version="1.0" encoding="UTF-8"?><s:Envelope {ns}>'
            f"<s:Header>{header}</s:Header><s:Body>{body}</s:Body></s:Envelope>").encode()


def rehost(url: str, host: str) -> str:
    """The same URL, pointed at `host`; port, path and query kept. Cameras
    hand out service addresses with stale or wildcard IPs in them."""
    if not url:
        return url
    p = urlsplit(url)
    if not p.hostname or p.hostname == host:
        return url
    auth = p.netloc.rpartition("@")[0]
    netloc = (f"{auth}@" if auth else "") + (f"[{host}]" if ":" in host else host)
    if p.port:
        netloc += f":{p.port}"
    return urlunsplit(p._replace(netloc=netloc))


def with_credentials(uri: str, user: str, password: str) -> str:
    """rtsp://host/... -> rtsp://user:pass@host/... (unless it already has some)."""
    p = urlsplit(uri)
    if not user or p.username is not None:
        return uri
    netloc = f"{quote(user, safe='')}:{quote(password, safe='')}@{p.netloc}"
    return urlunsplit(p._replace(netloc=netloc))


def mask(uri: str) -> str:
    """The URL for printing: the password replaced by ***."""
    return re.sub(r"(//[^:/@]+:)[^@]*@", r"\1***@", uri)


def parse_fault(root) -> tuple[str, str]:
    fault = root.find(".//s:Body/s:Fault", NS)
    if fault is None:
        return "", ""
    # The most specific subcode: Sender / NotAuthorized, say.
    codes = [c.text.strip() for c in fault.iter(f"{{{NS['s']}}}Value") if c.text]
    reason = _text(fault, "s:Reason/s:Text")
    return (codes[-1] if codes else "fault"), reason


# ── Data ────────────────────────────────────────────────────────────────────
@dataclass
class Range:
    lo: float
    hi: float

    def span(self, v: float) -> float:
        """0..1 (a position, a speed magnitude) onto lo..hi."""
        return self.lo + max(0.0, min(1.0, v)) * (self.hi - self.lo)

    def signed(self, v: float) -> float:
        """-1..1 (a velocity, a step) onto the range, 0 staying 0: +1 is hi,
        -1 is lo. A range with no negative side keeps our sign on its hi."""
        v = max(-1.0, min(1.0, v))
        if self.lo < 0:
            return v * (self.hi if v >= 0 else -self.lo)
        return v * self.hi

    def unscale(self, x: float) -> float:
        """Back to 0..1, for a position."""
        return 0.0 if self.hi == self.lo else (x - self.lo) / (self.hi - self.lo)


@dataclass
class Profile:
    token: str
    name: str
    encoding: str = ""
    width: int = 0
    height: int = 0
    fps: float = 0.0
    ptz_config: str = ""
    video_source: str = ""


@dataclass
class ZoomOptions:
    position: Range = field(default_factory=lambda: Range(0.0, 1.0))
    velocity: Range = field(default_factory=lambda: Range(-1.0, 1.0))
    translation: Range = field(default_factory=lambda: Range(-1.0, 1.0))
    speed: Range = field(default_factory=lambda: Range(0.0, 1.0))


@dataclass
class Status:
    zoom: float | None = None           # 0 wide .. 1 tele, None if the camera does not say
    zoom_raw: float | None = None
    moving: str = ""                    # IDLE / MOVING / UNKNOWN
    error: str = ""
    utc: str = ""


@dataclass
class Preset:
    token: str
    name: str
    zoom: float | None = None


# ── The camera ──────────────────────────────────────────────────────────────
class _OneCamera(urllib.request.HTTPPasswordMgr):
    """The same credentials for any URL. urllib's own manager matches on
    host:port, with :80 assumed — so a camera whose ONVIF is on 8899, or
    whose PTZ service is on another port than its device service, would be
    sent no credentials at all. Each opener only ever talks to one camera."""

    def __init__(self, user: str, password: str) -> None:
        super().__init__()
        self._creds = (user, password)

    def find_user_password(self, realm, authuri):
        return self._creds


def _http_opener(user: str, password: str):
    """HTTP Digest and Basic, for a camera that wants them instead of (or as
    well as) the WS-Security token in the SOAP header."""
    pm = _OneCamera(user, password)
    return urllib.request.build_opener(urllib.request.HTTPDigestAuthHandler(pm),
                                       urllib.request.HTTPBasicAuthHandler(pm))


class OnvifCamera:
    """One camera, one set of credentials. Thread-safe: calls are serialised,
    which is what a camera with a single-threaded SOAP server wants anyway."""

    def __init__(self, host: str, port: int = 80, user: str = DEFAULT_USER, password: str = "",
                 timeout: float = 4.0, device_url: str | None = None) -> None:
        self.host, self.port, self.user, self.password = host, port, user, password
        self.timeout = timeout
        hostport = f"[{host}]" if ":" in host else host
        self.device_url = device_url or f"http://{hostport}:{port}{DEVICE_PATH}"
        self.clock_offset = 0.0          # camera UTC minus ours, seconds
        self.services: dict[str, str] = {}
        self._profiles: list[Profile] | None = None
        self._zoom_opts: dict[str, ZoomOptions] = {}
        self._focus_speed: dict[str, Range | None] = {}
        self._no_timeout = False         # the camera faulted on ContinuousMove's Timeout
        self._lock = RLock()
        self._opener = _http_opener(user, password)

    # ── transport ───────────────────────────────────────────────────────────
    def _now(self) -> dt.datetime:
        return dt.datetime.now(dt.timezone.utc) + dt.timedelta(seconds=self.clock_offset)

    def call(self, url: str, body: str, auth: bool = True):
        """POST one SOAP request, return the Body's first child (the response)."""
        header = wsse_header(self.user, self.password, self._now()) if auth and self.user else ""
        req = urllib.request.Request(url, data=envelope(body, header), method="POST",
                                     headers={"Content-Type": "application/soap+xml; charset=utf-8"})
        with self._lock:
            try:
                with self._opener.open(req, timeout=self.timeout) as r:
                    data, status = r.read(), r.status
            except urllib.error.HTTPError as e:
                data, status = e.read() or b"", e.code
            except ValueError as e:
                raise OnvifError(f"HTTP auth the camera asks for is not supported here: {e}") from None
            except (urllib.error.URLError, OSError) as e:
                reason = getattr(e, "reason", e)
                raise Unreachable(f"{urlsplit(url).netloc}: {reason}") from None
        try:
            root = ET.fromstring(data)
        except ET.ParseError:
            if status in (401, 403):
                raise AuthError(f"HTTP {status}: user '{self.user}' and this password refused") from None
            raise OnvifError(f"HTTP {status}, not SOAP: {data[:120]!r}") from None
        code, reason = parse_fault(root)
        if code:
            if "NotAuthorized" in code or "NotAuthorized" in reason or status in (401, 403) \
                    or "FailedAuthentication" in code:
                raise AuthError(f"{reason or code}: user '{self.user}' and this password refused")
            raise SoapFault(code, reason, status)
        if status >= 400:
            raise OnvifError(f"HTTP {status}")
        body_el = root.find("s:Body", NS)
        return body_el[0] if body_el is not None and len(body_el) else None

    def _service(self, name: str) -> str:
        if not self.services:
            self.load_services()
        url = self.services.get(name)
        if not url:
            raise Unsupported(f"the camera reports no ONVIF {name} service")
        return url

    # ── device ──────────────────────────────────────────────────────────────
    def sync_clock(self) -> float:
        """Read the camera's clock (allowed without a login) and stamp every
        token in it from now on. Returns the offset in seconds."""
        resp = self.call(self.device_url, "<tds:GetSystemDateAndTime/>", auth=False)
        utc = resp.find(".//tt:UTCDateTime", NS) if resp is not None else None
        if utc is None:
            return self.clock_offset
        try:
            cam = dt.datetime(int(_text(utc, "tt:Date/tt:Year")), int(_text(utc, "tt:Date/tt:Month")),
                              int(_text(utc, "tt:Date/tt:Day")), int(_text(utc, "tt:Time/tt:Hour")),
                              int(_text(utc, "tt:Time/tt:Minute")), int(_text(utc, "tt:Time/tt:Second")),
                              tzinfo=dt.timezone.utc)
        except ValueError:
            return self.clock_offset
        self.clock_offset = (cam - dt.datetime.now(dt.timezone.utc)).total_seconds()
        return self.clock_offset

    def load_services(self) -> dict[str, str]:
        """Where the media, PTZ and imaging services are (GetCapabilities)."""
        resp = self.call(self.device_url,
                         "<tds:GetCapabilities><tds:Category>All</tds:Category></tds:GetCapabilities>")
        caps = resp.find("tds:Capabilities", NS) if resp is not None else None
        found = {"device": self.device_url}
        for name, tag in (("media", "tt:Media"), ("ptz", "tt:PTZ"), ("imaging", "tt:Imaging"),
                          ("events", "tt:Events")):
            url = _text(caps, f"{tag}/tt:XAddr")
            if url:
                found[name] = rehost(url, self.host)
        self.services = found
        return found

    def device_info(self) -> dict[str, str]:
        resp = self.call(self.device_url, "<tds:GetDeviceInformation/>")
        return {k: _text(resp, f"tds:{k}") for k in
                ("Manufacturer", "Model", "FirmwareVersion", "SerialNumber", "HardwareId")}

    # ── media ───────────────────────────────────────────────────────────────
    def profiles(self, refresh: bool = False) -> list[Profile]:
        if self._profiles is not None and not refresh:
            return self._profiles
        resp = self.call(self._service("media"), "<trt:GetProfiles/>")
        out = []
        for p in (resp.findall("trt:Profiles", NS) if resp is not None else []):
            vec = p.find("tt:VideoEncoderConfiguration", NS)
            ptz = p.find("tt:PTZConfiguration", NS)
            vsc = p.find("tt:VideoSourceConfiguration", NS)
            out.append(Profile(
                token=p.get("token", ""), name=_text(p, "tt:Name"),
                encoding=_text(vec, "tt:Encoding"),
                width=int(_float(_text(vec, "tt:Resolution/tt:Width"), 0)),
                height=int(_float(_text(vec, "tt:Resolution/tt:Height"), 0)),
                fps=_float(_text(vec, "tt:RateControl/tt:FrameRateLimit"), 0.0),
                ptz_config=ptz.get("token", "") if ptz is not None else "",
                video_source=_text(vsc, "tt:SourceToken")))
        if not out:
            raise OnvifError("the camera returned no media profiles")
        self._profiles = out
        return out

    def profile(self, which: int | str = 0) -> Profile:
        """By index (0 = main stream, 1 = sub stream, usually) or by token."""
        profs = self.profiles()
        if isinstance(which, int) or str(which).isdigit():
            i = int(which)
            if not 0 <= i < len(profs):
                raise OnvifError(f"no profile {i}: the camera has {len(profs)} (0..{len(profs) - 1})")
            return profs[i]
        for p in profs:
            if p.token == which or p.name == which:
                return p
        raise OnvifError(f"no profile '{which}': {', '.join(p.token for p in profs)}")

    def ptz_profile(self, which: int | str = 0) -> Profile:
        """The profile to send PTZ to: `which` if it carries a PTZ
        configuration, else the first one that does."""
        p = self.profile(which)
        if p.ptz_config:
            return p
        for q in self.profiles():
            if q.ptz_config:
                return q
        raise Unsupported("no media profile has a PTZ configuration, so the camera will take no zoom "
                          "commands over ONVIF. Check its web page (PTZ / zoom settings) or add one in "
                          "OnvifDeviceManager.")

    def stream_uri(self, which: int | str = 0, credentials: bool = True) -> str:
        p = self.profile(which)
        body = ("<trt:GetStreamUri><trt:StreamSetup><tt:Stream>RTP-Unicast</tt:Stream>"
                "<tt:Transport><tt:Protocol>RTSP</tt:Protocol></tt:Transport></trt:StreamSetup>"
                f"<trt:ProfileToken>{_x(p.token)}</trt:ProfileToken></trt:GetStreamUri>")
        uri = rehost(_text(self.call(self._service("media"), body), "trt:MediaUri/tt:Uri"), self.host)
        if not uri:
            raise OnvifError(f"no stream URI for profile {p.token}")
        return with_credentials(uri, self.user, self.password) if credentials else uri

    def snapshot_uri(self, which: int | str = 0) -> str:
        p = self.profile(which)
        body = f"<trt:GetSnapshotUri><trt:ProfileToken>{_x(p.token)}</trt:ProfileToken></trt:GetSnapshotUri>"
        return rehost(_text(self.call(self._service("media"), body), "trt:MediaUri/tt:Uri"), self.host)

    def snapshot(self, which: int | str = 0) -> bytes:
        """One JPEG, over HTTP, with the camera's own auth (Digest or Basic)."""
        uri = self.snapshot_uri(which)
        if not uri:
            raise Unsupported("the camera gives no snapshot URI: grab a frame from the RTSP stream instead")
        try:
            with _http_opener(self.user, self.password).open(uri, timeout=max(self.timeout, 8.0)) as r:
                return r.read()
        except urllib.error.HTTPError as e:
            raise OnvifError(f"snapshot: HTTP {e.code} from {mask(uri)}") from None
        except (urllib.error.URLError, OSError) as e:
            raise Unreachable(f"snapshot: {getattr(e, 'reason', e)}") from None

    # ── zoom (PTZ service) ──────────────────────────────────────────────────
    def zoom_options(self, which: int | str = 0) -> ZoomOptions:
        """The camera's own ranges, so 0..1 and -1..1 mean the same on any
        camera. Defaults (the ONVIF generic spaces) if it will not say."""
        p = self.ptz_profile(which)
        if p.ptz_config in self._zoom_opts:
            return self._zoom_opts[p.ptz_config]
        opts = ZoomOptions()
        try:
            resp = self.call(self._service("ptz"),
                             "<tptz:GetConfigurationOptions><tptz:ConfigurationToken>"
                             f"{_x(p.ptz_config)}</tptz:ConfigurationToken></tptz:GetConfigurationOptions>")
            spaces = resp.find(".//tt:Spaces", NS) if resp is not None else None

            def rng(tag: str, default: Range) -> Range:
                el = spaces.find(f"tt:{tag}/tt:XRange", NS) if spaces is not None else None
                if el is None:
                    return default
                lo, hi = _float(_text(el, "tt:Min"), default.lo), _float(_text(el, "tt:Max"), default.hi)
                return Range(lo, hi) if hi > lo else default

            opts = ZoomOptions(position=rng("AbsoluteZoomPositionSpace", opts.position),
                               velocity=rng("ContinuousZoomVelocitySpace", opts.velocity),
                               translation=rng("RelativeZoomTranslationSpace", opts.translation),
                               speed=rng("ZoomSpeedSpace", opts.speed))
        except SoapFault:
            pass                                    # keep the generic spaces
        self._zoom_opts[p.ptz_config] = opts
        return opts

    def zoom_continuous(self, speed: float, timeout: float | None = 5.0, which: int | str = 0) -> None:
        """Zoom at `speed`, -1 (out, full speed) .. +1 (in, full speed),
        until stop() — or until `timeout` seconds pass, which the camera
        enforces itself: a dropped link or a crashed program cannot leave it
        zooming. Call again before then to keep going."""
        p = self.ptz_profile(which)
        v = self.zoom_options(which).velocity.signed(speed)

        def body(with_timeout: bool) -> str:
            t = f"<tptz:Timeout>{_duration(timeout)}</tptz:Timeout>" if with_timeout and timeout else ""
            return (f"<tptz:ContinuousMove><tptz:ProfileToken>{_x(p.token)}</tptz:ProfileToken>"
                    f'<tptz:Velocity><tt:Zoom x="{_num(v)}"/></tptz:Velocity>{t}</tptz:ContinuousMove>')

        if timeout and not self._no_timeout:
            try:
                self.call(self._service("ptz"), body(True))
                return
            except SoapFault:
                self._no_timeout = True             # some firmware rejects Timeout: send without
        self.call(self._service("ptz"), body(False))

    def stop(self, which: int | str = 0) -> None:
        """Stop zoom (and pan/tilt, which this camera has none of)."""
        p = self.ptz_profile(which)
        self.call(self._service("ptz"),
                  f"<tptz:Stop><tptz:ProfileToken>{_x(p.token)}</tptz:ProfileToken>"
                  "<tptz:PanTilt>true</tptz:PanTilt><tptz:Zoom>true</tptz:Zoom></tptz:Stop>")

    def zoom_absolute(self, position: float, speed: float | None = None, which: int | str = 0) -> None:
        """Go to `position`, 0 = widest .. 1 = full 36x. NOT linear in
        magnification: on most lenses 0.5 is well under 18x."""
        p = self.ptz_profile(which)
        o = self.zoom_options(which)
        spd = f'<tptz:Speed><tt:Zoom x="{_num(o.speed.span(speed))}"/></tptz:Speed>' if speed is not None else ""
        self.call(self._service("ptz"),
                  f"<tptz:AbsoluteMove><tptz:ProfileToken>{_x(p.token)}</tptz:ProfileToken>"
                  f'<tptz:Position><tt:Zoom x="{_num(o.position.span(position))}"/></tptz:Position>'
                  f"{spd}</tptz:AbsoluteMove>")

    def zoom_relative(self, delta: float, which: int | str = 0) -> None:
        """Move by `delta`, -1..1 of the camera's translation range."""
        p = self.ptz_profile(which)
        t = self.zoom_options(which).translation.signed(delta)
        self.call(self._service("ptz"),
                  f"<tptz:RelativeMove><tptz:ProfileToken>{_x(p.token)}</tptz:ProfileToken>"
                  f'<tptz:Translation><tt:Zoom x="{_num(t)}"/></tptz:Translation></tptz:RelativeMove>')

    def status(self, which: int | str = 0) -> Status:
        p = self.ptz_profile(which)
        resp = self.call(self._service("ptz"),
                         f"<tptz:GetStatus><tptz:ProfileToken>{_x(p.token)}</tptz:ProfileToken></tptz:GetStatus>")
        st = resp.find("tptz:PTZStatus", NS) if resp is not None else None
        out = Status(moving=_text(st, "tt:MoveStatus/tt:Zoom"), error=_text(st, "tt:Error"),
                     utc=_text(st, "tt:UtcTime"))
        z = st.find("tt:Position/tt:Zoom", NS) if st is not None else None
        if z is not None and z.get("x") is not None:
            out.zoom_raw = _float(z.get("x"), 0.0)
            out.zoom = max(0.0, min(1.0, self.zoom_options(which).position.unscale(out.zoom_raw)))
        return out

    # ── presets ─────────────────────────────────────────────────────────────
    def presets(self, which: int | str = 0) -> list[Preset]:
        p = self.ptz_profile(which)
        resp = self.call(self._service("ptz"),
                         f"<tptz:GetPresets><tptz:ProfileToken>{_x(p.token)}</tptz:ProfileToken></tptz:GetPresets>")
        rng = self.zoom_options(which).position
        out = []
        for el in (resp.findall("tptz:Preset", NS) if resp is not None else []):
            z = el.find("tt:PTZPosition/tt:Zoom", NS)
            zoom = rng.unscale(_float(z.get("x"), 0.0)) if z is not None and z.get("x") else None
            out.append(Preset(token=el.get("token", ""), name=_text(el, "tt:Name"), zoom=zoom))
        return out

    def find_preset(self, key: str, which: int | str = 0) -> Preset:
        """By token first, then by name (case-insensitive)."""
        ps = self.presets(which)
        for p in ps:
            if p.token == key:
                return p
        for p in ps:
            if p.name.lower() == key.lower():
                return p
        have = ", ".join(f"{p.token}={p.name}" for p in ps) or "none"
        raise OnvifError(f"no preset '{key}' (the camera has: {have})")

    def goto_preset(self, key: str, which: int | str = 0) -> Preset:
        pre = self.find_preset(key, which)
        p = self.ptz_profile(which)
        self.call(self._service("ptz"),
                  f"<tptz:GotoPreset><tptz:ProfileToken>{_x(p.token)}</tptz:ProfileToken>"
                  f"<tptz:PresetToken>{_x(pre.token)}</tptz:PresetToken></tptz:GotoPreset>")
        return pre

    def set_preset(self, name: str, which: int | str = 0) -> str:
        """Store the current zoom as `name`. Overwrites a preset of that name."""
        p = self.ptz_profile(which)
        existing = next((q for q in self.presets(which) if q.name.lower() == name.lower()), None)
        tok = f"<tptz:PresetToken>{_x(existing.token)}</tptz:PresetToken>" if existing else ""
        resp = self.call(self._service("ptz"),
                         f"<tptz:SetPreset><tptz:ProfileToken>{_x(p.token)}</tptz:ProfileToken>"
                         f"<tptz:PresetName>{_x(name)}</tptz:PresetName>{tok}</tptz:SetPreset>")
        return _text(resp, "tptz:PresetToken") or (existing.token if existing else "")

    def remove_preset(self, key: str, which: int | str = 0) -> Preset:
        pre = self.find_preset(key, which)
        p = self.ptz_profile(which)
        self.call(self._service("ptz"),
                  f"<tptz:RemovePreset><tptz:ProfileToken>{_x(p.token)}</tptz:ProfileToken>"
                  f"<tptz:PresetToken>{_x(pre.token)}</tptz:PresetToken></tptz:RemovePreset>")
        return pre

    # ── focus (imaging service) ─────────────────────────────────────────────
    def _source(self, which: int | str) -> str:
        src = self.profile(which).video_source
        if not src:
            raise Unsupported("the profile names no video source, so imaging (focus) cannot be addressed")
        return src

    def imaging_settings(self, which: int | str = 0):
        resp = self.call(self._service("imaging"),
                         f"<timg:GetImagingSettings><timg:VideoSourceToken>{_x(self._source(which))}"
                         "</timg:VideoSourceToken></timg:GetImagingSettings>")
        return resp.find("timg:ImagingSettings", NS) if resp is not None else None

    def focus_mode(self, which: int | str = 0) -> str:
        """AUTO or MANUAL, or '' if the camera does not report one."""
        return _text(self.imaging_settings(which), "tt:Focus/tt:AutoFocusMode")

    def set_focus_mode(self, mode: str, which: int | str = 0) -> None:
        mode = mode.upper()
        if mode not in ("AUTO", "MANUAL"):
            raise ValueError("focus mode is AUTO or MANUAL")
        src = self._source(which)
        url = self._service("imaging")

        def send(settings_xml: str) -> None:
            self.call(url, f"<timg:SetImagingSettings><timg:VideoSourceToken>{_x(src)}</timg:VideoSourceToken>"
                           f"{settings_xml}<timg:ForcePersistence>true</timg:ForcePersistence>"
                           "</timg:SetImagingSettings>")

        # First the camera's own settings, back to it with only the mode
        # changed: some firmware rejects a partial set. Then a partial one:
        # other firmware rejects its own read-only fields being sent back.
        current = self.imaging_settings(which)
        mode_el = current.find("tt:Focus/tt:AutoFocusMode", NS) if current is not None else None
        if mode_el is not None:
            mode_el.text = mode
            try:
                send(ET.tostring(current, encoding="unicode"))
                return
            except SoapFault:
                pass
        send(f"<timg:ImagingSettings><tt:Focus><tt:AutoFocusMode>{mode}</tt:AutoFocusMode>"
             "</tt:Focus></timg:ImagingSettings>")

    def _focus_speed_range(self, src: str) -> Range | None:
        if src not in self._focus_speed:
            rng = None
            try:
                resp = self.call(self._service("imaging"),
                                 f"<timg:GetMoveOptions><timg:VideoSourceToken>{_x(src)}"
                                 "</timg:VideoSourceToken></timg:GetMoveOptions>")
                el = resp.find(".//tt:Continuous/tt:Speed", NS) if resp is not None else None
                if el is not None:
                    lo, hi = _float(_text(el, "tt:Min"), 0.0), _float(_text(el, "tt:Max"), 0.0)
                    rng = Range(lo, hi) if hi > lo else None
            except SoapFault:
                pass
            self._focus_speed[src] = rng
        return self._focus_speed[src]

    def focus_continuous(self, speed: float, which: int | str = 0) -> None:
        """Drive focus, -1 near .. +1 far (ONVIF's sign: positive is toward
        infinity), until focus_stop(). Needs MANUAL focus on most cameras."""
        src = self._source(which)
        speed = max(-1.0, min(1.0, speed))
        rng = self._focus_speed_range(src)
        v = rng.signed(speed) if rng is not None else speed
        self.call(self._service("imaging"),
                  f"<timg:Move><timg:VideoSourceToken>{_x(src)}</timg:VideoSourceToken><timg:Focus>"
                  f"<tt:Continuous><tt:Speed>{_num(v)}</tt:Speed></tt:Continuous></timg:Focus></timg:Move>")

    def focus_stop(self, which: int | str = 0) -> None:
        self.call(self._service("imaging"),
                  f"<timg:Stop><timg:VideoSourceToken>{_x(self._source(which))}</timg:VideoSourceToken></timg:Stop>")

    # ── finding it ──────────────────────────────────────────────────────────
    @classmethod
    def connect(cls, host: str | None = None, port: int | None = None, user: str = DEFAULT_USER,
                password: str | None = None, timeout: float = 4.0, log=None) -> "OnvifCamera":
        """Find the camera and log in to it.

        host None: DEFAULT_HOSTS, the on-link ones. port None: the usual ONVIF
        ports, first one that answers SOAP. password None: '123456', then
        empty. Raises Unreachable / AuthError with what was tried."""
        log = log or (lambda _msg: None)
        hosts = [host] if host else list(DEFAULT_HOSTS)
        ports = [port] if port else list(ONVIF_PORTS)
        found: OnvifCamera | None = None
        tried = []
        for h in hosts:
            if not host and not on_link(h):
                tried.append(f"{h} (no port of ours is on its network)")
                continue
            for pt in ports:
                tried.append(f"{h}:{pt}")
                if not _tcp_open(h, pt, 0.8):
                    continue
                cam = cls(h, pt, user, "", timeout)
                try:
                    cam.sync_clock()
                except (Unreachable, OnvifError) as e:
                    log(f"{h}:{pt} is open but is not ONVIF ({e})")
                    continue
                found = cam
                break
            if found:
                break
        if found is None:
            silent = [h for h in hosts if arp_silent(h)]
            if silent:                      # say that first: it is what to go and look at
                raise Unreachable(f"{', '.join(silent)} does not answer on the network at all (no ARP reply): "
                                  "is it powered, its cable in, its switch port in the cameras' VLAN?")
            raise Unreachable("no ONVIF answer at " + ", ".join(tried))
        log(f"ONVIF at {found.device_url} (camera clock {found.clock_offset:+.0f} s from ours)")

        passwords = [password] if password is not None else list(DEFAULT_PASSWORDS)
        last: Exception | None = None
        for pw in passwords:
            cam = cls(found.host, found.port, user, pw, timeout)
            cam.clock_offset = found.clock_offset
            try:
                cam.load_services()
                cam.profiles()              # needs a login on every camera seen so far
                if password is None:
                    log(f"logged in as '{user}' with the {'factory password' if pw else 'empty password'}")
                return cam
            except AuthError as e:
                last = e
        shown = " or ".join(repr(p) for p in passwords)
        raise AuthError(f"{last} — tried password {shown}. Pass --password, or set ZOOM_CAM_PASSWORD")


def on_link(host: str) -> bool:
    """True when `host` is reached on one of our ports directly, not through a
    gateway. Off-link, a TCP test lies: the 4G router accepts a connection to
    ANY address (measured here: 10.99.99.99 "connecting" in
    20 ms), and every probe then waits out its timeout on nothing."""
    try:
        out = subprocess.run(["ip", "-o", "route", "get", host], capture_output=True,
                             text=True, timeout=2).stdout
    except (OSError, subprocess.SubprocessError):
        return True                                 # cannot tell: let the probe decide
    return bool(out) and " via " not in out


def arp_silent(host: str) -> bool:
    """True when this machine asked for `host` on its own network and nothing answered: the kernel's ARP entry
    for it is incomplete (flags 0). Then no port, no password and no profile can help: the camera is off,
    unplugged, or behind a switch port it cannot be reached through. Linux only; False when it cannot tell."""
    try:
        with open("/proc/net/arp") as f:
            rows = [line.split() for line in f.readlines()[1:]]
    except OSError:
        return False
    return any(r[0] == host and len(r) >= 4 and r[2] == "0x0" for r in rows)


def _tcp_open(host: str, port: int, timeout: float) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


# ── WS-Discovery ────────────────────────────────────────────────────────────
WSD_ADDR = ("239.255.255.250", 3702)


def probe_message(message_id: str | None = None) -> bytes:
    mid = message_id or f"uuid:{uuid.uuid4()}"
    return (f'<?xml version="1.0" encoding="UTF-8"?>'
            f'<e:Envelope xmlns:e="{NS["s"]}" xmlns:w="{NS["wsa"]}" xmlns:d="{NS["wsd"]}" xmlns:dn="{NS["dn"]}">'
            f"<e:Header><w:MessageID>{mid}</w:MessageID>"
            '<w:To e:mustUnderstand="true">urn:schemas-xmlsoap-org:ws:2005:04:discovery</w:To>'
            '<w:Action e:mustUnderstand="true">http://schemas.xmlsoap.org/ws/2005/04/discovery/Probe</w:Action>'
            "</e:Header><e:Body><d:Probe><d:Types>dn:NetworkVideoTransmitter</d:Types></d:Probe>"
            "</e:Body></e:Envelope>").encode()


def parse_probe_match(data: bytes) -> list[dict]:
    try:
        root = ET.fromstring(data)
    except ET.ParseError:
        return []
    out = []
    for m in root.iter(f"{{{NS['wsd']}}}ProbeMatch"):
        scopes = _text(m, "wsd:Scopes").split()
        out.append({
            "endpoint": _text(m, "wsa:EndpointReference/wsa:Address"),
            "xaddrs": _text(m, "wsd:XAddrs").split(),
            "name": _scope(scopes, "name"),
            "hardware": _scope(scopes, "hardware"),
        })
    return out


def _scope(scopes: list[str], key: str) -> str:
    for s in scopes:
        m = re.match(rf"onvif://www\.onvif\.org/{key}/(.*)", s)
        if m:
            return unquote(m.group(1))
    return ""


def local_ipv4s() -> list[str]:
    """This machine's IPv4 addresses that a camera could be beside: no
    loopback, no docker bridges, no VPN. Multicast leaves through ONE
    interface per socket, so discovery has to ask on each."""
    try:
        out = subprocess.run(["ip", "-4", "-o", "addr", "show"], capture_output=True,
                             text=True, timeout=2).stdout
    except (OSError, subprocess.SubprocessError):
        return [""]
    ips = []
    for line in out.splitlines():
        f = line.split()
        if len(f) < 4:
            continue
        ifname, addr = f[1], f[3].split("/")[0]
        if ifname == "lo" or ifname.startswith(("docker", "br-", "veth", "tailscale", "virbr", "zt")):
            continue
        ips.append(addr)
    return ips or [""]


def discover(timeout: float = 2.5, unicast: tuple[str, ...] = DEFAULT_HOSTS) -> list[dict]:
    """WS-Discovery Probe: multicast out of every real interface, and unicast
    straight to the leaflet's addresses (which works even where multicast
    does not). Returns one dict per device that answered."""
    msg = probe_message()
    socks = []
    for ip in local_ipv4s():
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        try:
            s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 2)
            if ip:
                s.bind((ip, 0))
                s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(ip))
            s.sendto(msg, WSD_ADDR)
            for h in unicast:
                try:
                    s.sendto(msg, (h, WSD_ADDR[1]))
                except OSError:
                    pass
            s.setblocking(False)
            socks.append(s)
        except OSError:
            s.close()
    found: dict[str, dict] = {}
    end = time.monotonic() + timeout
    try:
        while socks and time.monotonic() < end:
            ready, _, _ = select.select(socks, [], [], max(0.0, end - time.monotonic()))
            for s in ready:
                try:
                    data, (src, _p) = s.recvfrom(65535)
                except OSError:
                    continue
                for m in parse_probe_match(data):
                    m["ip"] = src
                    found.setdefault(m["endpoint"] or src, m)
    finally:
        for s in socks:
            s.close()
    return list(found.values())


# ── Command line ────────────────────────────────────────────────────────────
def _ok(msg: str) -> None:
    print(f"   ✓ {msg}", flush=True)


def _warn(msg: str) -> None:
    print(f"   ! {msg}", flush=True)


def _step(msg: str) -> None:
    print(f"   • {msg}", flush=True)


def _connect(args) -> OnvifCamera:
    return OnvifCamera.connect(args.host, args.port, args.user, args.password, args.timeout,
                               log=_step if args.verbose else None)


def cmd_discover(args) -> int:
    found = discover(args.wait)
    if not found:
        _warn("nothing answered WS-Discovery")
        _step("camera powered (12 V) and on a wired port? `ip -br addr` should show 192.168.1.x on it")
        _step("some firmware has discovery off: try `onvif_cam.py info --host 192.168.1.10` anyway")
        return 1
    for m in found:
        _ok(f"{m['ip']:15s}  {m['name'] or '?'}  {m['hardware']}")
        for x in m["xaddrs"]:
            print(f"        {x}")
    return 0


def cmd_info(args) -> int:
    cam = _connect(args)
    info = cam.device_info()
    _ok(f"{info['Manufacturer']} {info['Model']}  firmware {info['FirmwareVersion']}  serial {info['SerialNumber']}")
    _step(f"ONVIF {cam.device_url}   camera clock {cam.clock_offset:+.0f} s from this machine's")
    for name, url in cam.services.items():
        if name != "device":
            print(f"        {name:8s} {url}")
    for i, p in enumerate(cam.profiles()):
        try:
            uri = mask(cam.stream_uri(i))
        except OnvifError as e:
            uri = f"(no stream URI: {e})"
        ptz = "PTZ" if p.ptz_config else "no PTZ"
        print(f"     [{i}] {p.token:14s} {p.encoding:5s} {p.width}x{p.height} {p.fps:g} fps  {ptz}\n"
              f"         {uri}")
    try:
        o = cam.zoom_options(args.profile)
        _step(f"zoom: position {o.position.lo:g}..{o.position.hi:g}  velocity {o.velocity.lo:g}..{o.velocity.hi:g}")
        st = cam.status(args.profile)
        if st.zoom is not None:
            _ok(f"zoom now {st.zoom:.3f} (0 wide .. 1 tele)  {st.moving or ''}")
    except OnvifError as e:
        _warn(f"zoom: {e}")
    try:
        mode = cam.focus_mode(args.profile)
        _step(f"focus mode: {mode or 'not reported'}")
    except OnvifError as e:
        _warn(f"focus: {e}")
    return 0


def cmd_status(args) -> int:
    cam = _connect(args)
    st = cam.status(args.profile)
    z = f"{st.zoom:.3f}" if st.zoom is not None else "?"
    print(f"zoom {z}  raw {st.zoom_raw}  {st.moving or '-'}  {st.error or ''}")
    return 0


def _run_for(start, stop, seconds: float) -> None:
    """start(); wait; stop() — and stop() on Ctrl-C too."""
    start()
    try:
        time.sleep(max(0.0, seconds))
    finally:
        stop()


def cmd_zoom(args) -> int:
    cam = _connect(args)
    a = args.action
    if a in ("in", "out"):
        speed = abs(args.speed) * (1 if a == "in" else -1)
        _run_for(lambda: cam.zoom_continuous(speed, timeout=args.duration + 2, which=args.profile),
                 lambda: cam.stop(args.profile), args.duration)
    elif a == "stop":
        cam.stop(args.profile)
    elif a == "to":
        if args.value is None or not 0.0 <= args.value <= 1.0:
            print("zoom to needs a position 0..1 (0 wide, 1 = 36x)", file=sys.stderr)
            return 2
        cam.zoom_absolute(args.value, which=args.profile)
    elif a == "by":
        if args.value is None:
            print("zoom by needs a step -1..1", file=sys.stderr)
            return 2
        cam.zoom_relative(args.value, which=args.profile)
    if a != "stop":
        time.sleep(0.3)
    try:
        st = cam.status(args.profile)
        if st.zoom is not None:
            _ok(f"zoom {st.zoom:.3f}  {st.moving}")
    except OnvifError:
        pass
    return 0


def cmd_focus(args) -> int:
    cam = _connect(args)
    a = args.action
    if a in ("auto", "manual"):
        cam.set_focus_mode(a, args.profile)
        _ok(f"focus mode {cam.focus_mode(args.profile) or a.upper()}")
    elif a in ("near", "far"):
        speed = abs(args.speed) * (1 if a == "far" else -1)
        _run_for(lambda: cam.focus_continuous(speed, args.profile),
                 lambda: cam.focus_stop(args.profile), args.duration)
    elif a == "stop":
        cam.focus_stop(args.profile)
    return 0


def cmd_preset(args) -> int:
    cam = _connect(args)
    a = args.action
    if a == "list":
        ps = cam.presets(args.profile)
        if not ps:
            _step("no presets stored")
        for p in ps:
            z = f"zoom {p.zoom:.3f}" if p.zoom is not None else ""
            print(f"   {p.token:>6s}  {p.name:20s} {z}")
        return 0
    if not args.name:
        print(f"preset {a} needs a name or token", file=sys.stderr)
        return 2
    if a == "set":
        _ok(f"stored '{args.name}' as token {cam.set_preset(args.name, args.profile)}")
    elif a == "goto":
        p = cam.goto_preset(args.name, args.profile)
        _ok(f"going to {p.token} '{p.name}'")
    elif a == "remove":
        p = cam.remove_preset(args.name, args.profile)
        _ok(f"removed {p.token} '{p.name}'")
    return 0


def cmd_uri(args) -> int:
    cam = _connect(args)
    print(cam.stream_uri(args.profile, credentials=not args.no_credentials))
    return 0


def cmd_snapshot(args) -> int:
    cam = _connect(args)
    data = cam.snapshot(args.profile)
    with open(args.out, "wb") as f:
        f.write(data)
    _ok(f"{args.out}: {len(data)} bytes")
    return 0


def build_parser() -> argparse.ArgumentParser:
    env = os.environ
    common = argparse.ArgumentParser(add_help=False)
    g = common.add_argument_group("connection")
    g.add_argument("--host", default=env.get("ZOOM_CAM_IP"),
                   help=f"camera IP (default $ZOOM_CAM_IP, else {' then '.join(DEFAULT_HOSTS)})")
    g.add_argument("--port", type=int, default=int(env["ZOOM_CAM_ONVIF_PORT"]) if env.get("ZOOM_CAM_ONVIF_PORT") else None,
                   help=f"ONVIF HTTP port (default: first of {', '.join(map(str, ONVIF_PORTS))} that answers)")
    g.add_argument("--user", default=env.get("ZOOM_CAM_USER", DEFAULT_USER))
    g.add_argument("--password", default=env.get("ZOOM_CAM_PASSWORD"),
                   help="default $ZOOM_CAM_PASSWORD, else try '123456' then empty")
    g.add_argument("--profile", default="0", help="media profile: index (0 main, 1 sub) or token")
    g.add_argument("--timeout", type=float, default=4.0, help="seconds per request (default 4)")
    g.add_argument("-v", "--verbose", action="store_true", help="say how it found and logged in to the camera")

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("discover", help="WS-Discovery on every wired port")
    p.add_argument("--wait", type=float, default=2.5, help="seconds to listen (default 2.5)")
    p.set_defaults(fn=cmd_discover)

    sub.add_parser("info", parents=[common], help="model, profiles, stream URLs, zoom ranges").set_defaults(fn=cmd_info)
    sub.add_parser("status", parents=[common], help="zoom position").set_defaults(fn=cmd_status)

    p = sub.add_parser("zoom", parents=[common], help="in / out / to POS / by STEP / stop")
    p.add_argument("action", choices=("in", "out", "to", "by", "stop"))
    p.add_argument("value", nargs="?", type=float, help="to: 0..1   by: -1..1")
    p.add_argument("--speed", type=float, default=0.5, help="in/out: 0..1 (default 0.5)")
    p.add_argument("--for", dest="duration", type=float, default=1.0, help="in/out: seconds (default 1)")
    p.set_defaults(fn=cmd_zoom)

    p = sub.add_parser("focus", parents=[common], help="near / far / stop / auto / manual")
    p.add_argument("action", choices=("near", "far", "stop", "auto", "manual"))
    p.add_argument("--speed", type=float, default=0.5, help="near/far: 0..1 (default 0.5)")
    p.add_argument("--for", dest="duration", type=float, default=0.5, help="near/far: seconds (default 0.5)")
    p.set_defaults(fn=cmd_focus)

    p = sub.add_parser("preset", parents=[common], help="list / set NAME / goto NAME / remove NAME")
    p.add_argument("action", choices=("list", "set", "goto", "remove"))
    p.add_argument("name", nargs="?")
    p.set_defaults(fn=cmd_preset)

    p = sub.add_parser("uri", parents=[common], help="print the RTSP URL")
    p.add_argument("--no-credentials", action="store_true", help="without user:password@")
    p.set_defaults(fn=cmd_uri)

    p = sub.add_parser("snapshot", parents=[common], help="save one JPEG")
    p.add_argument("out", nargs="?", default="zoom_camera.jpg")
    p.set_defaults(fn=cmd_snapshot)
    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if hasattr(args, "profile"):
        args.profile = int(args.profile) if str(args.profile).isdigit() else args.profile
    try:
        return args.fn(args)
    except Unreachable as e:
        print(f"   ✗ camera unreachable: {e}", file=sys.stderr)
        print("     12 V on the camera? cable in? this machine on its network? (the vehicle's camera is "
              "192.168.8.162: this machine needs 192.168.8.x, ugv_camera/config/ipcams.yaml)", file=sys.stderr)
        return 3
    except AuthError as e:
        print(f"   ✗ login refused: {e}", file=sys.stderr)
        return 4
    except OnvifError as e:
        print(f"   ✗ {e}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    sys.exit(main())
