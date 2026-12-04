"""onvif_cam.py against a fake camera on localhost. No camera, no network.

    python3 ugv/tools/zoom_camera/test_onvif_cam.py        (host: standard library only)
    python3 -m pytest ugv/tools/zoom_camera -q             (container)

The fake is strict where real cameras are: it checks the WS-Security digest
itself, rejects a token stamped more than 10 s from ITS clock (set to the year
2000, as a camera with no NTP is), hands out service addresses with the wrong
host in them, and in one mode accepts nothing but HTTP Digest.
"""

from __future__ import annotations

import base64
import datetime as dt
import hashlib
import io
import os
import re
import sys
import threading
import unittest
import xml.etree.ElementTree as ET
from contextlib import redirect_stdout
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import onvif_cam as oc  # noqa: E402

NS = oc.NS
CAM_EPOCH = dt.datetime(2000, 1, 1, 0, 0, 5, tzinfo=dt.timezone.utc)


class FakeCamera:
    """State, and the SOAP answers of a zoom-only box camera."""

    def __init__(self, password="123456", mode="wsse", pos_range=(0.0, 1.0), vel_range=(-1.0, 1.0),
                 reject_timeout=False, focus_speed=(-1.0, 1.0)):
        self.user, self.password, self.mode = "admin", password, mode
        self.pos_range, self.vel_range = pos_range, vel_range
        self.reject_timeout = reject_timeout
        self.focus_speed = focus_speed
        self.zoom = pos_range[0]
        self.velocity = 0.0
        self.timeouts: list[str] = []
        self.stops = 0
        self.presets = {"1": ("wide", pos_range[0])}
        self.focus_mode = "AUTO"
        self.focus_moves: list[float] = []
        self.focus_stops = 0
        self.ops: list[str] = []
        self.started = dt.datetime.now(dt.timezone.utc)
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), self._handler())
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()

    def now(self) -> dt.datetime:
        return CAM_EPOCH + (dt.datetime.now(dt.timezone.utc) - self.started)

    # ── auth ────────────────────────────────────────────────────────────────
    def wsse_ok(self, root) -> bool:
        tok = root.find(".//wsse:UsernameToken", NS)
        if tok is None:
            return False
        user = oc._text(tok, "wsse:Username")
        digest = oc._text(tok, "wsse:Password")
        nonce = base64.b64decode(oc._text(tok, "wsse:Nonce"))
        created = oc._text(tok, "wsu:Created")
        want = base64.b64encode(hashlib.sha1(nonce + created.encode() + self.password.encode()).digest()).decode()
        when = dt.datetime.strptime(created, "%Y-%m-%dT%H:%M:%SZ").replace(tzinfo=dt.timezone.utc)
        return user == self.user and digest == want and abs((when - self.now()).total_seconds()) < 10

    def digest_ok(self, header: str, method: str) -> bool:
        if not header.startswith("Digest "):
            return False
        f = dict(re.findall(r'(\w+)="?([^",]*)"?', header[7:]))
        ha1 = hashlib.md5(f"{f['username']}:cam:{self.password}".encode()).hexdigest()
        ha2 = hashlib.md5(f"{method}:{f['uri']}".encode()).hexdigest()
        want = hashlib.md5(f"{ha1}:{f['nonce']}:{f['nc']}:{f['cnonce']}:{f['qop']}:{ha2}".encode()).hexdigest()
        return f.get("username") == self.user and f.get("response") == want

    # ── answers ─────────────────────────────────────────────────────────────
    def answer(self, op: str, req) -> str:
        base = f"http://10.0.0.99:{self.port}"          # the wrong host, as cameras do
        lo, hi = self.pos_range
        if op == "GetCapabilities":
            return ("<tds:GetCapabilitiesResponse><tds:Capabilities>"
                    f"<tt:Device><tt:XAddr>{base}/onvif/device_service</tt:XAddr></tt:Device>"
                    f"<tt:Imaging><tt:XAddr>{base}/onvif/imaging</tt:XAddr></tt:Imaging>"
                    f"<tt:Media><tt:XAddr>{base}/onvif/media</tt:XAddr></tt:Media>"
                    f"<tt:PTZ><tt:XAddr>{base}/onvif/ptz</tt:XAddr></tt:PTZ>"
                    "</tds:Capabilities></tds:GetCapabilitiesResponse>")
        if op == "GetDeviceInformation":
            return ("<tds:GetDeviceInformationResponse><tds:Manufacturer>NetworkAI</tds:Manufacturer>"
                    "<tds:Model>36X</tds:Model><tds:FirmwareVersion>V5.00</tds:FirmwareVersion>"
                    "<tds:SerialNumber>SN1</tds:SerialNumber><tds:HardwareId>HW</tds:HardwareId>"
                    "</tds:GetDeviceInformationResponse>")
        if op == "GetProfiles":
            def prof(tok, w, h, ptz):
                p = (f'<tt:PTZConfiguration token="PTZ_000"><tt:Name>ptz</tt:Name></tt:PTZConfiguration>'
                     if ptz else "")
                return (f'<trt:Profiles token="{tok}" fixed="true"><tt:Name>{tok}</tt:Name>'
                        '<tt:VideoSourceConfiguration token="VSC"><tt:SourceToken>VS_000</tt:SourceToken>'
                        "</tt:VideoSourceConfiguration>"
                        f'<tt:VideoEncoderConfiguration token="E{tok}"><tt:Encoding>H265</tt:Encoding>'
                        f"<tt:Resolution><tt:Width>{w}</tt:Width><tt:Height>{h}</tt:Height></tt:Resolution>"
                        "<tt:RateControl><tt:FrameRateLimit>25</tt:FrameRateLimit></tt:RateControl>"
                        f"</tt:VideoEncoderConfiguration>{p}</trt:Profiles>")
            return ("<trt:GetProfilesResponse>" + prof("Profile_000", 3840, 2160, True)
                    + prof("Profile_001", 640, 360, False) + "</trt:GetProfilesResponse>")
        if op == "GetStreamUri":
            tok = oc._text(req, "trt:ProfileToken")
            return (f"<trt:GetStreamUriResponse><trt:MediaUri><tt:Uri>rtsp://10.0.0.99:554/{tok}</tt:Uri>"
                    "</trt:MediaUri></trt:GetStreamUriResponse>")
        if op == "GetConfigurationOptions":
            vlo, vhi = self.vel_range
            return ("<tptz:GetConfigurationOptionsResponse><tptz:PTZConfigurationOptions><tt:Spaces>"
                    "<tt:AbsoluteZoomPositionSpace><tt:URI>x</tt:URI>"
                    f"<tt:XRange><tt:Min>{lo}</tt:Min><tt:Max>{hi}</tt:Max></tt:XRange></tt:AbsoluteZoomPositionSpace>"
                    "<tt:ContinuousZoomVelocitySpace><tt:URI>x</tt:URI>"
                    f"<tt:XRange><tt:Min>{vlo}</tt:Min><tt:Max>{vhi}</tt:Max></tt:XRange></tt:ContinuousZoomVelocitySpace>"
                    "</tt:Spaces></tptz:PTZConfigurationOptions></tptz:GetConfigurationOptionsResponse>")
        if op in ("ContinuousMove", "Stop", "AbsoluteMove", "RelativeMove", "GetStatus", "GetPresets",
                  "GotoPreset", "SetPreset", "RemovePreset"):
            tok = oc._text(req, "tptz:ProfileToken")
            if tok != "Profile_000":
                raise _Fault("ter:NoProfile", f"{tok} has no PTZ configuration")
        if op == "ContinuousMove":
            if self.reject_timeout and req.find("tptz:Timeout", NS) is not None:
                raise _Fault("ter:InvalidArgVal", "Timeout not supported")
            self.velocity = float(req.find("tptz:Velocity/tt:Zoom", NS).get("x"))
            self.timeouts.append(oc._text(req, "tptz:Timeout"))
            return "<tptz:ContinuousMoveResponse/>"
        if op == "Stop":
            self.velocity = 0.0
            self.stops += 1
            return "<tptz:StopResponse/>"
        if op == "AbsoluteMove":
            self.zoom = float(req.find("tptz:Position/tt:Zoom", NS).get("x"))
            return "<tptz:AbsoluteMoveResponse/>"
        if op == "RelativeMove":
            self.zoom = min(hi, max(lo, self.zoom + float(req.find("tptz:Translation/tt:Zoom", NS).get("x"))))
            return "<tptz:RelativeMoveResponse/>"
        if op == "GetStatus":
            moving = "MOVING" if self.velocity else "IDLE"
            return ("<tptz:GetStatusResponse><tptz:PTZStatus><tt:Position>"
                    f'<tt:Zoom x="{self.zoom}" space="x"/></tt:Position>'
                    f"<tt:MoveStatus><tt:Zoom>{moving}</tt:Zoom></tt:MoveStatus>"
                    "<tt:UtcTime>2000-01-01T00:00:05Z</tt:UtcTime></tptz:PTZStatus></tptz:GetStatusResponse>")
        if op == "GetPresets":
            items = "".join(f'<tptz:Preset token="{t}"><tt:Name>{n}</tt:Name><tt:PTZPosition>'
                            f'<tt:Zoom x="{z}"/></tt:PTZPosition></tptz:Preset>'
                            for t, (n, z) in self.presets.items())
            return f"<tptz:GetPresetsResponse>{items}</tptz:GetPresetsResponse>"
        if op == "SetPreset":
            tok = oc._text(req, "tptz:PresetToken") or str(len(self.presets) + 1)
            self.presets[tok] = (oc._text(req, "tptz:PresetName"), self.zoom)
            return f"<tptz:SetPresetResponse><tptz:PresetToken>{tok}</tptz:PresetToken></tptz:SetPresetResponse>"
        if op == "GotoPreset":
            self.zoom = self.presets[oc._text(req, "tptz:PresetToken")][1]
            return "<tptz:GotoPresetResponse/>"
        if op == "RemovePreset":
            del self.presets[oc._text(req, "tptz:PresetToken")]
            return "<tptz:RemovePresetResponse/>"
        if op == "GetImagingSettings":
            return ("<timg:GetImagingSettingsResponse><timg:ImagingSettings>"
                    "<tt:Brightness>50</tt:Brightness>"
                    f"<tt:Focus><tt:AutoFocusMode>{self.focus_mode}</tt:AutoFocusMode></tt:Focus>"
                    "</timg:ImagingSettings></timg:GetImagingSettingsResponse>")
        if op == "SetImagingSettings":
            assert oc._text(req, "timg:VideoSourceToken") == "VS_000"
            self.focus_mode = oc._text(req, "timg:ImagingSettings/tt:Focus/tt:AutoFocusMode")
            return "<timg:SetImagingSettingsResponse/>"
        if op == "GetMoveOptions":
            flo, fhi = self.focus_speed
            return ("<timg:GetMoveOptionsResponse><timg:MoveOptions><tt:Continuous><tt:Speed>"
                    f"<tt:Min>{flo}</tt:Min><tt:Max>{fhi}</tt:Max></tt:Speed></tt:Continuous>"
                    "</timg:MoveOptions></timg:GetMoveOptionsResponse>")
        if op == "Move":
            self.focus_moves.append(float(oc._text(req, "timg:Focus/tt:Continuous/tt:Speed")))
            return "<timg:MoveResponse/>"
        if op == "Stop_imaging":
            self.focus_stops += 1
            return "<timg:StopResponse/>"
        raise _Fault("ter:ActionNotSupported", op)

    def _handler(self):
        cam = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_POST(self):
                data = self.rfile.read(int(self.headers.get("Content-Length", 0)))
                root = ET.fromstring(data)
                req = root.find("s:Body", NS)[0]
                op = req.tag.split("}")[1]
                if op == "Stop" and self.path.endswith("/imaging"):
                    op = "Stop_imaging"
                cam.ops.append(op)
                if op != "GetSystemDateAndTime":
                    if cam.mode == "digest":
                        if not cam.digest_ok(self.headers.get("Authorization", ""), "POST"):
                            self.send_response(401)
                            self.send_header("WWW-Authenticate",
                                             'Digest realm="cam", nonce="n0nce", qop="auth", algorithm=MD5')
                            self.send_header("Content-Length", "0")
                            self.end_headers()
                            return
                    elif not cam.wsse_ok(root):
                        return self._send(400, _fault("ter:NotAuthorized", "Sender not Authorized"))
                if op == "GetSystemDateAndTime":
                    n = cam.now()
                    body = ("<tds:GetSystemDateAndTimeResponse><tds:SystemDateAndTime><tt:UTCDateTime>"
                            f"<tt:Time><tt:Hour>{n.hour}</tt:Hour><tt:Minute>{n.minute}</tt:Minute>"
                            f"<tt:Second>{n.second}</tt:Second></tt:Time>"
                            f"<tt:Date><tt:Year>{n.year}</tt:Year><tt:Month>{n.month}</tt:Month>"
                            f"<tt:Day>{n.day}</tt:Day></tt:Date></tt:UTCDateTime>"
                            "</tds:SystemDateAndTime></tds:GetSystemDateAndTimeResponse>")
                    return self._send(200, body)
                try:
                    self._send(200, cam.answer(op, req))
                except _Fault as f:
                    self._send(400, _fault(f.code, f.reason))

            def _send(self, status, body):
                out = oc.envelope(body)
                self.send_response(status)
                self.send_header("Content-Type", "application/soap+xml")
                self.send_header("Content-Length", str(len(out)))
                self.end_headers()
                self.wfile.write(out)

        return H


class _Fault(Exception):
    def __init__(self, code, reason):
        super().__init__(reason)
        self.code, self.reason = code, reason


def _fault(code, reason):
    return (f'<s:Fault><s:Code><s:Value>s:Sender</s:Value><s:Subcode><s:Value>{code}</s:Value>'
            f'</s:Subcode></s:Code><s:Reason><s:Text xml:lang="en">{reason}</s:Text></s:Reason></s:Fault>')


# ── Tests ───────────────────────────────────────────────────────────────────
class PureFunctions(unittest.TestCase):
    def test_wsse_digest(self):
        nonce = b"0123456789abcdef"
        now = dt.datetime(2026, 12, 4, 10, 0, 0, tzinfo=dt.timezone.utc)
        hdr = oc.wsse_header("admin", "123456", now, nonce)
        want = base64.b64encode(hashlib.sha1(nonce + b"2026-12-04T10:00:00Z" + b"123456").digest()).decode()
        self.assertIn(f">{want}</wsse:Password>", hdr)
        self.assertIn("<wsu:Created>2026-12-04T10:00:00Z</wsu:Created>", hdr)

    def test_rehost_and_credentials(self):
        self.assertEqual(oc.rehost("http://0.0.0.0:8899/onvif/ptz", "192.168.1.10"),
                         "http://192.168.1.10:8899/onvif/ptz")
        self.assertEqual(oc.rehost("rtsp://192.168.1.10/a?b=1", "192.168.1.10"), "rtsp://192.168.1.10/a?b=1")
        u = oc.with_credentials("rtsp://192.168.1.10:554/live", "admin", "p@ss:1")
        self.assertEqual(u, "rtsp://admin:p%40ss%3A1@192.168.1.10:554/live")
        self.assertEqual(oc.with_credentials(u, "x", "y"), u)            # keeps what is there
        self.assertEqual(oc.mask(u), "rtsp://admin:***@192.168.1.10:554/live")

    def test_ranges(self):
        r = oc.Range(-1.0, 1.0)
        self.assertEqual((r.signed(0.5), r.signed(-1.0), r.signed(2.0)), (0.5, -1.0, 1.0))
        r = oc.Range(-7.0, 3.0)                     # asymmetric: each side to its own end
        self.assertEqual((r.signed(1.0), r.signed(-1.0), r.signed(0.0)), (3.0, -7.0, 0.0))
        self.assertEqual(oc.Range(0.0, 8.0).signed(-0.5), -4.0)      # unsigned range: our sign kept
        p = oc.Range(-1.0, 1.0)                     # a position range that is symmetric
        self.assertEqual((p.span(0.0), p.span(1.0), p.span(0.5)), (-1.0, 1.0, 0.0))
        self.assertAlmostEqual(oc.Range(100.0, 3600.0).unscale(1850.0), 0.5)

    def test_duration_and_numbers(self):
        self.assertEqual(oc._duration(2), "PT2S")
        self.assertEqual(oc._duration(0.5), "PT0.5S")
        self.assertEqual(oc._num(1e-7), "0")
        self.assertEqual(oc._num(-0.25), "-0.25")

    def test_probe_match(self):
        msg = oc.probe_message("uuid:1").decode()
        self.assertIn("dn:NetworkVideoTransmitter", msg)
        reply = (f'<e:Envelope xmlns:e="{NS["s"]}" xmlns:w="{NS["wsa"]}" xmlns:d="{NS["wsd"]}"><e:Body>'
                 "<d:ProbeMatches><d:ProbeMatch><w:EndpointReference><w:Address>urn:uuid:abc</w:Address>"
                 "</w:EndpointReference><d:Scopes>onvif://www.onvif.org/name/IPC%20Zoom "
                 "onvif://www.onvif.org/hardware/36X onvif://www.onvif.org/type/video_encoder</d:Scopes>"
                 "<d:XAddrs>http://192.168.1.10:8899/onvif/device_service</d:XAddrs>"
                 "</d:ProbeMatch></d:ProbeMatches></e:Body></e:Envelope>").encode()
        (m,) = oc.parse_probe_match(reply)
        self.assertEqual((m["name"], m["hardware"], m["endpoint"]), ("IPC Zoom", "36X", "urn:uuid:abc"))
        self.assertEqual(m["xaddrs"], ["http://192.168.1.10:8899/onvif/device_service"])
        self.assertEqual(oc.parse_probe_match(b"not xml"), [])


class AgainstFakeCamera(unittest.TestCase):
    def make(self, **kw) -> FakeCamera:
        cam = FakeCamera(**kw)
        self.addCleanup(cam.close)
        return cam

    def connect(self, fake, password=None):
        return oc.OnvifCamera.connect("127.0.0.1", fake.port, password=password, timeout=3)

    def test_login_follows_the_camera_clock(self):
        fake = self.make()
        cam = self.connect(fake)
        self.assertLess(cam.clock_offset, -800_000_000)           # 2000 vs now: tokens must use its time
        self.assertEqual(cam.password, "123456")
        self.assertEqual(cam.device_info()["Model"], "36X")
        self.assertEqual(cam.services["ptz"], f"http://127.0.0.1:{fake.port}/onvif/ptz")    # rehosted

    def test_without_the_offset_it_is_refused(self):
        fake = self.make()
        cam = oc.OnvifCamera("127.0.0.1", fake.port, password="123456")
        with self.assertRaises(oc.AuthError):                      # no sync_clock(): today's date
            cam.load_services()

    def test_empty_password_is_the_fallback(self):
        fake = self.make(password="")
        self.assertEqual(self.connect(fake).password, "")

    def test_wrong_password(self):
        fake = self.make(password="secret")
        with self.assertRaises(oc.AuthError):
            self.connect(fake)
        self.assertEqual(self.connect(fake, password="secret").password, "secret")

    def test_http_digest_only_camera(self):
        fake = self.make(mode="digest")
        cam = self.connect(fake)
        self.assertEqual(cam.profiles()[0].token, "Profile_000")
        with self.assertRaises(oc.AuthError):
            self.connect(fake, password="nope")

    def test_profiles_and_stream_uri(self):
        fake = self.make()
        cam = self.connect(fake)
        main, sub = cam.profiles()
        self.assertEqual((main.width, main.height, main.encoding, main.ptz_config), (3840, 2160, "H265", "PTZ_000"))
        self.assertEqual((sub.ptz_config, sub.video_source), ("", "VS_000"))
        self.assertEqual(cam.stream_uri(1), "rtsp://admin:123456@127.0.0.1:554/Profile_001")
        self.assertEqual(cam.stream_uri(0, credentials=False), "rtsp://127.0.0.1:554/Profile_000")

    def test_zoom(self):
        fake = self.make(pos_range=(0.0, 1.0))
        cam = self.connect(fake)
        cam.zoom_continuous(0.5)
        self.assertEqual((fake.velocity, fake.timeouts[-1]), (0.5, "PT5S"))
        self.assertEqual(cam.status().moving, "MOVING")
        cam.stop()
        self.assertEqual((fake.velocity, fake.stops), (0.0, 1))
        cam.zoom_absolute(0.25)
        st = cam.status()
        self.assertEqual((st.zoom, st.moving), (0.25, "IDLE"))
        cam.zoom_relative(0.5)
        self.assertAlmostEqual(cam.status().zoom, 0.75)

    def test_zoom_in_the_cameras_own_units(self):
        fake = self.make(pos_range=(0.0, 1000.0), vel_range=(-7.0, 7.0))
        cam = self.connect(fake)
        cam.zoom_continuous(-1.0)
        self.assertEqual(fake.velocity, -7.0)
        cam.zoom_absolute(0.4)
        self.assertEqual(fake.zoom, 400.0)
        self.assertAlmostEqual(cam.status().zoom, 0.4)

    def test_ptz_goes_to_the_profile_that_has_it(self):
        fake = self.make()
        cam = self.connect(fake)
        cam.zoom_continuous(1.0, which=1)          # the sub stream has no PTZ: sent to main's
        self.assertEqual(fake.velocity, 1.0)

    def test_firmware_that_rejects_timeout(self):
        fake = self.make(reject_timeout=True)
        cam = self.connect(fake)
        cam.zoom_continuous(0.3)
        cam.zoom_continuous(0.4)
        self.assertEqual(fake.velocity, 0.4)
        self.assertEqual(fake.timeouts, ["", ""])
        self.assertEqual(fake.ops.count("ContinuousMove"), 3)     # one refused, then never again

    def test_presets(self):
        fake = self.make()
        cam = self.connect(fake)
        cam.zoom_absolute(0.6)
        tok = cam.set_preset("tree line")
        cam.zoom_absolute(0.0)
        self.assertEqual(cam.goto_preset("TREE LINE").token, tok)
        self.assertAlmostEqual(fake.zoom, 0.6)
        cam.zoom_absolute(0.9)
        self.assertEqual(cam.set_preset("tree line"), tok)        # same name: overwritten, not added
        self.assertEqual(len(cam.presets()), 2)
        cam.remove_preset(tok)
        self.assertEqual([p.name for p in cam.presets()], ["wide"])
        with self.assertRaises(oc.OnvifError):
            cam.goto_preset("nope")

    def test_focus(self):
        fake = self.make(focus_speed=(0.0, 8.0))
        cam = self.connect(fake)
        self.assertEqual(cam.focus_mode(), "AUTO")
        cam.set_focus_mode("manual")
        self.assertEqual(cam.focus_mode(), "MANUAL")
        cam.focus_continuous(-0.5)
        cam.focus_stop()
        self.assertEqual((fake.focus_moves, fake.focus_stops), ([-4.0], 1))

    def test_command_line(self):
        fake = self.make()
        base = ["--host", "127.0.0.1", "--port", str(fake.port)]
        out = io.StringIO()
        with redirect_stdout(out):
            self.assertEqual(oc.main(["zoom", "to", "0.5", *base]), 0)
            self.assertEqual(oc.main(["zoom", "in", "--for", "0.05", *base]), 0)
            self.assertEqual(oc.main(["preset", "set", "home", *base]), 0)
            self.assertEqual(oc.main(["uri", "--profile", "1", *base]), 0)
            self.assertEqual(oc.main(["info", *base]), 0)
        self.assertEqual(fake.velocity, 0.0)                       # zoom in --for: stopped again
        self.assertIn("rtsp://admin:123456@127.0.0.1:554/Profile_001", out.getvalue())
        self.assertIn("NetworkAI 36X", out.getvalue())
        self.assertNotIn(":123456@127.0.0.1:554/Profile_000", out.getvalue())   # info masks it
        self.assertEqual(oc.main(["status", "--host", "127.0.0.1", "--port", "1"]), 3)


if __name__ == "__main__":
    unittest.main(verbosity=1)
