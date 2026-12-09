#!/usr/bin/env python3
"""An IP camera's RTSP stream as a JPEG topic, for the operator console: /ugv/cam/<name>/image_raw/compressed.

    ros2 launch ugv_camera ipcams.launch.py            the CCTV (the console's FRONT), rear and zoom cameras
    ros2 run ugv_camera ipcam_node.py --ros-args -p name:=rear -p url:='rtsp://...'

Why the DGX decodes it, and not the console: the console's Qt WebEngine (PyPI PySide6) has no H.264 / H.265
— it plays VP8, VP9 and AV1 only (measured 2026-12-08) — so MediaMTX's WebRTC page of these cameras, which the
Martin UGV app shows, stays black in it. Here Ubuntu's OpenCV (its FFmpeg) decodes the stream; the frames go out as JPEG
over rosbridge, the way the front camera does.

The camera: `url` (rtsp://user:pass@host/...), or `host` + `user` + `password`, and its RTSP URL is asked over
ONVIF (ugv/tools/zoom_camera/onvif_cam.py), profile `profile` (1 is usually the substream: less to decode),
falling back to profile 0. `onvif_port` 0 tries the usual ports.

`ptz: true` (the zoom camera): its lens too, over ONVIF (ugv/tools/zoom_camera/zoom_control.py), on
    /ugv/cam/<name>/ptz/command  std_msgs/String, JSON: {"zoom": -1..1} (- out, + in) and {"focus": -1..1}
                                 (- near, + far), repeated every ~0.2 s while held, 0 to stop; {"wide": true}
                                 all the way out; {"stop": true}. Not repeated for 1 s: stopped.
    /ugv/cam/<name>/ptz/state    std_msgs/String, JSON, 4 Hz while subscribed: {"state", "ok", "error", "zoom",
                                 "moving", "wide", "focusing", "camera"}; "zoom" (0..1) only from a camera that
                                 reports its position (the vehicle's does not: it shows "13X" in the picture)
No password set: the camera's factory logins are tried (123456, then none); a camera without `ptz` gets exactly
the one set, as a Dahua locks its account after a few bad logins.

The stream is open only while something subscribes, and closed `idle_close_s` after the last one leaves: an
operator looks at one camera at a time, and decoding the others for nobody costs a core each.

Before FFmpeg opens it, one RTSP DESCRIBE with the login (rtsp_login): a refused login is tried again only after
LOGIN_RETRY_S, because a Dahua camera locks its account for 30 min after 5 bad logins and FFmpeg's retries would
get there in half a minute; a camera that cannot be reached says from which of this machine's addresses.
"""

import base64
import glob
import hashlib
import importlib.util
import json
import os
import re
import socket
import sys
import threading
import time
import urllib.parse
from pathlib import Path

# FFmpeg options for every capture this process opens, set before cv2 is imported: TCP (RTSP over UDP loses
# packets on the vehicle's switch and shows as smeared frames), and no buffering (the newest frame, not a queue).
os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay")


def import_cv2():
    """Ubuntu's OpenCV (python3-opencv, in the image for this), not the container's pip one: NVIDIA's
    opencv-python-headless 5.0 bundles an FFmpeg without the RTSP demuxer, so every camera failed in a few ms
    ("VIDEOIO(FFMPEG): can't create capture"; 2026-12-08). Only the cv2 module comes from there, loaded by file,
    so numpy and the rest stay the container's (as ugv/tools/semantics/gui_cv2.py does)."""
    if "cv2" in sys.modules:
        return sys.modules["cv2"]
    for path in sorted(glob.glob("/usr/lib/python3/dist-packages/cv2*.so")):
        spec = importlib.util.spec_from_file_location("cv2", path)
        mod = importlib.util.module_from_spec(spec)
        sys.modules["cv2"] = mod
        try:
            spec.loader.exec_module(mod)
            return mod
        except Exception:  # an Ubuntu OpenCV that does not load here: the default one
            del sys.modules["cv2"]
    import cv2
    return cv2


cv2 = import_cv2()
import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy  # noqa: E402
from sensor_msgs.msg import CompressedImage  # noqa: E402
from std_msgs.msg import String  # noqa: E402

ONVIF_SUBDIR = Path("ugv") / "tools" / "zoom_camera"
LOGIN_RETRY_S = 600.0
PTZ_STATE_S = 0.25


def mask(url: str) -> str:
    """The URL for the log: the passwords as *** (user:password@, and a query's password=, which some cameras'
    stream URLs carry)."""
    url = re.sub(r"(?i)([?&](?:password|passwd|pwd)=)[^&]*", r"\1***", url)
    if "@" not in url or "//" not in url:
        return url
    head, rest = url.split("//", 1)
    cred, host = rest.split("@", 1)
    return f"{head}//{cred.split(':', 1)[0]}:***@{host}" if ":" in cred else url


class LoginRefused(RuntimeError):
    """The camera answered and refused the login (or wants one and none is set)."""


def digest_response(user, realm, password, method, uri, nonce, qop="", cnonce="", nc="00000001") -> str:
    md5 = lambda s: hashlib.md5(s.encode()).hexdigest()  # noqa: E731
    ha1, ha2 = md5(f"{user}:{realm}:{password}"), md5(f"{method}:{uri}")
    return md5(f"{ha1}:{nonce}:{nc}:{cnonce}:{qop}:{ha2}" if qop else f"{ha1}:{nonce}:{ha2}")


def authorization(offers: list[str], user: str, password: str, uri: str) -> str:
    """The Authorization header for one of the camera's WWW-Authenticate offers: Digest if offered, else Basic."""
    for offer in offers:
        if offer[:6].lower() == "digest":
            f = {k.lower(): a or b for k, a, b in re.findall(r'(\w+)\s*=\s*(?:"([^"]*)"|([^,\s]*))', offer[6:])}
            realm, nonce = f.get("realm", ""), f.get("nonce", "")
            qop = "auth" if "auth" in [q.strip() for q in f.get("qop", "").split(",")] else ""
            cnonce = os.urandom(8).hex() if qop else ""
            out = (f'Digest username="{user}", realm="{realm}", nonce="{nonce}", uri="{uri}", '
                   f'response="{digest_response(user, realm, password, "DESCRIBE", uri, nonce, qop, cnonce)}"')
            if qop:
                out += f', qop=auth, nc=00000001, cnonce="{cnonce}"'
            if f.get("opaque"):
                out += f', opaque="{f["opaque"]}"'
            return out
    if any(o[:5].lower() == "basic" for o in offers):
        return "Basic " + base64.b64encode(f"{user}:{password}".encode()).decode()
    raise RuntimeError(f"the camera asks for a login this node cannot give: {offers}")


def describe(sock, uri: str, cseq: int, auth: str = "") -> tuple[int, list[str]]:
    """One RTSP DESCRIBE on an open connection: the status and the WWW-Authenticate offers."""
    req = f"DESCRIBE {uri} RTSP/1.0\r\nCSeq: {cseq}\r\nAccept: application/sdp\r\nUser-Agent: ugv-ipcam\r\n"
    sock.sendall((req + (f"Authorization: {auth}\r\n" if auth else "") + "\r\n").encode())
    data = b""
    while b"\r\n\r\n" not in data:
        chunk = sock.recv(4096)
        if not chunk or len(data) > 65536:
            raise RuntimeError("the camera closed the RTSP connection without a reply")
        data += chunk
    head, _, body = data.partition(b"\r\n\r\n")
    lines = head.decode("latin-1").split("\r\n")
    first = lines[0].split()
    if len(first) < 2 or not first[0].startswith("RTSP/") or not first[1].isdigit():
        raise RuntimeError(f"not an RTSP reply: {lines[0][:60]!r}")
    headers = [(k.strip().lower(), v.strip()) for k, _, v in (h.partition(":") for h in lines[1:])]
    length = next((int(v) for k, v in headers if k == "content-length" and v.isdigit()), 0)
    while len(body) < length:                        # the SDP, read so a second request's reply starts clean
        chunk = sock.recv(4096)
        if not chunk:
            break
        body += chunk
    return int(first[1]), [v for k, v in headers if k == "www-authenticate"]


def source_for(host: str, port: int) -> str:
    """'; from this machine's <ip>', and a hint when that address is not on the camera's /24: the packets then go
    out the default route (the Wi-Fi), because this machine has no address on the camera's network."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect((host, port))                  # UDP connect sends nothing: it only picks the route
            src = s.getsockname()[0]
    except OSError:
        return ""
    same = src.rsplit(".", 1)[0] == host.rsplit(".", 1)[0]
    return f"; from this machine's {src}" + ("" if same else f", not on {host}'s network: see config/ipcams.yaml")


def rtsp_login(url: str, timeout: float = 5.0) -> None:
    """Is the camera there, and does it take the URL's login? One DESCRIBE (two with the login), so a wrong
    password costs the camera one failed login. LoginRefused for a refused login, RuntimeError for the rest."""
    u = urllib.parse.urlsplit(url)
    if u.scheme.lower() != "rtsp" or not u.hostname:
        return
    host, port = u.hostname, u.port or 554
    user, password = urllib.parse.unquote(u.username or ""), urllib.parse.unquote(u.password or "")
    uri = urllib.parse.urlunsplit((u.scheme, u.netloc.rsplit("@", 1)[-1], u.path or "/", u.query, ""))
    try:
        sock = socket.create_connection((host, port), timeout=timeout)
    except OSError as e:
        raise RuntimeError(f"{host}:{port} unreachable ({e.strerror or e}){source_for(host, port)}") from None
    with sock:
        sock.settimeout(timeout)
        status, offers = describe(sock, uri, 1)
        if status == 401:
            if not (user or password):
                raise LoginRefused(f"{host} wants a login and none is set (ipcams.local.yaml)")
            status, _ = describe(sock, uri, 2, authorization(offers, user, password, uri))
            if status == 401:
                raise LoginRefused(f"{host} refused user '{user}' and this password (ipcams.local.yaml)")
    if status != 200:
        raise RuntimeError(f"RTSP {status} for {mask(url)}" + (": no such stream (the path?)" if status == 404 else ""))


def load_zoom_control():
    """ugv/tools/zoom_camera/zoom_control.py (and onvif_cam.py beside it): from the source tree, found from here."""
    tries = [Path(os.environ["UGV_REPO"]) / ONVIF_SUBDIR] if os.environ.get("UGV_REPO") else []
    tries += [p / ONVIF_SUBDIR for p in Path(os.path.realpath(__file__)).parents] + [Path("/workspace") / ONVIF_SUBDIR]
    for d in tries:
        if (d / "zoom_control.py").is_file():
            sys.path.insert(0, str(d))
            import zoom_control
            return zoom_control
    raise ImportError("zoom_control.py not found (ugv/tools/zoom_camera)")


class IpCamNode(Node):
    def __init__(self):
        super().__init__("ipcam")
        p = lambda n, d: self.declare_parameter(n, d).value  # noqa: E731
        self.name = p("name", "cctv")
        self.url = p("url", "")
        self.host, self.user, self.password = p("host", ""), p("user", ""), p("password", "")
        self.onvif_port, self.profile = int(p("onvif_port", 0)), int(p("profile", 1))
        self.ptz = bool(p("ptz", False))
        self.fps, self.width = float(p("fps", 10.0)), int(p("width", 640))
        self.quality, self.idle_close_s = int(p("jpeg_quality", 50)), float(p("idle_close_s", 10.0))
        self.frame_id = p("frame_id", f"{self.name}_camera_link")
        self.session = self.onvif_session()
        self.zoom = self.start_zoom() if self.ptz else None

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.topic = f"/ugv/cam/{self.name}/image_raw/compressed"
        self.pub = self.create_publisher(CompressedImage, self.topic, qos)
        self.lock = threading.Lock()
        self.frame, self.frame_t, self.sent_t = None, 0.0, 0.0
        self.want_until = 0.0
        self.said = None
        self.stop = threading.Event()
        self.reader_thread = threading.Thread(target=self.reader, name=f"ipcam_{self.name}", daemon=True)
        self.reader_thread.start()
        self.create_timer(1.0 / max(self.fps, 1.0), self.tick)
        where = mask(self.url) if self.url else (f"{self.host} (ONVIF)" if self.host else "nothing configured")
        self.get_logger().info(f"{self.name}: {where} -> {self.topic}, opened while watched")

    def onvif_session(self):
        """The camera's ONVIF login, one for the stream's URL and the lens; None if neither needs ONVIF."""
        if self.url and not self.ptz:
            return None
        u = urllib.parse.urlsplit(self.url) if self.url else None
        host = self.host or (u.hostname if u else "")
        if not host:
            return None
        user = self.user or urllib.parse.unquote((u.username if u else "") or "")
        password = self.password or urllib.parse.unquote((u.password if u else "") or "")
        if not password and self.ptz:
            password = None                          # the zoom camera: its factory logins (zoom_control.py)
        zc = load_zoom_control()
        return zc.OnvifSession(host, self.onvif_port, user, password, log=self.onvif_log)

    def onvif_log(self, text):
        self.get_logger().info(f"{self.name}: {text}")

    def zoom_warn(self, text):
        self.get_logger().warn(f"{self.name}: {text}")

    def start_zoom(self):
        if self.session is None:
            self.get_logger().error(f"{self.name}: ptz: true needs the camera's host (or url): no zoom")
            return None
        zc = load_zoom_control()
        zoom = zc.ZoomControl(self.session, self.profile, log=self.onvif_log, warn=self.zoom_warn)
        base = f"/ugv/cam/{self.name}/ptz"
        self.ptz_pub = self.create_publisher(String, f"{base}/state", 10)
        self.create_subscription(String, f"{base}/command", self.on_ptz_command, 10)
        self.create_timer(PTZ_STATE_S, self.ptz_tick)
        self.ptz_said = ""
        zoom.start()
        self.get_logger().info(f"{self.name}: zoom on {base}/command, state on {base}/state")
        return zoom

    def on_ptz_command(self, msg):
        try:
            err = self.zoom.command(json.loads(msg.data))
        except ValueError:
            err = f"not JSON: {msg.data[:80]!r}"
        if err and err != self.ptz_said:              # once per distinct mistake, not once per repeat
            self.ptz_said = err
            self.get_logger().warn(f"{self.name}: ptz/command: {err}")

    def ptz_tick(self):
        watched = self.ptz_pub.get_subscription_count() > 0
        self.zoom.watched = watched                   # logs in and polls only while the console shows it
        if watched:
            self.ptz_pub.publish(String(data=json.dumps(self.zoom.state())))

    def say(self, text, warn=True):
        """Once per distinct reason, not once a retry."""
        if text != self.said:
            self.said = text
            if warn:    # two call sites: rclpy raises if one line logs at two severities
                self.get_logger().warn(text)
            else:
                self.get_logger().info(text)

    # ── the stream, on its own thread (the only one that touches the VideoCapture) ──
    def resolve(self) -> str:
        if self.url:
            return self.url
        if self.session is None:
            raise RuntimeError("no url and no host: set them in ugv_camera/config/ipcams.local.yaml")
        oc, host = self.session.oc, self.session.host
        try:
            try:
                return self.session.call(lambda cam: cam.stream_uri(self.profile))
            except (oc.AuthError, oc.Unreachable):   # not profile 0 as well: that would be a second bad login
                raise
            except oc.OnvifError:                    # no such profile, a fault: the main stream
                return self.session.call(lambda cam: cam.stream_uri(0))
        except oc.AuthError as e:
            raise LoginRefused(f"{host} (ONVIF): {e}") from None
        except oc.Unreachable as e:
            raise RuntimeError(f"{e}{source_for(host, self.session.port or 80)}") from None

    def open(self):
        url = self.resolve()
        rtsp_login(url)
        params = [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 8000, cv2.CAP_PROP_READ_TIMEOUT_MSEC, 5000]
        cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG, params)
        if not cap.isOpened():
            cap.release()
            raise RuntimeError(f"cannot open {mask(url)} (the camera took the login: codec, path?)")
        self.say(f"{self.name}: streaming {mask(url)}", warn=False)
        return cap

    def reader(self):
        cap, backoff, fails = None, 1.0, 0
        while not self.stop.is_set():
            if time.monotonic() > self.want_until:
                if cap is not None:
                    cap.release()
                    cap = None
                    self.say(f"{self.name}: nobody watching, stream closed", warn=False)
                self.stop.wait(0.2)
                continue
            if cap is None:
                try:
                    cap, backoff, fails = self.open(), 1.0, 0
                except LoginRefused as e:
                    self.say(f"{self.name}: {e}; next try in {LOGIN_RETRY_S / 60:.0f} min "
                             f"(a Dahua locks its account after 5 bad logins); fix it and restart ipcams.sh")
                    self.stop.wait(LOGIN_RETRY_S)
                    continue
                except Exception as e:  # ONVIF faults, timeouts, a camera that is off: all retried
                    self.say(f"{self.name}: {e}")
                    self.stop.wait(backoff)
                    backoff = min(backoff * 2, 30.0)
                    continue
            ok, frame = cap.read()
            if not ok or frame is None:
                fails += 1
                if fails >= 10:
                    self.say(f"{self.name}: the stream stopped, reopening")
                    cap.release()
                    cap = None
                continue
            fails = 0
            with self.lock:
                self.frame, self.frame_t = frame, time.monotonic()
        if cap is not None:
            cap.release()

    # ── publishing, at fps, only while watched ──
    def tick(self):
        now = time.monotonic()
        if self.pub.get_subscription_count() > 0:
            self.want_until = now + self.idle_close_s
        with self.lock:
            frame, t = self.frame, self.frame_t
        if frame is None or t <= self.sent_t or now - t > 2.0 or self.pub.get_subscription_count() == 0:
            return
        self.sent_t = t
        h, w = frame.shape[:2]
        if self.width and w > self.width:
            frame = cv2.resize(frame, (self.width, int(h * self.width / w)), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), self.quality])
        if ok:
            msg = CompressedImage()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            msg.format = "jpeg"
            msg.data = buf.tobytes()
            self.pub.publish(msg)

    def destroy_node(self):
        self.stop.set()
        if self.zoom is not None:
            self.zoom.stop()                         # and the lens, if it was moving
        # The reader out of OpenCV before Python exits: a thread still inside VideoCapture.read() when the
        # interpreter finalizes takes the process down with it (exit -6 "FATAL: exception not rethrown", or
        # SIGTRAP; measured 2026-12-09). A read returns within a frame, or after its 5 s timeout.
        self.reader_thread.join(timeout=6.0)
        super().destroy_node()


def main():
    rclpy.init()
    node = IpCamNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
