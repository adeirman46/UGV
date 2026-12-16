"""One MAVLink connection to the flight controller. No ROS.

    link = FcuLink("eth:10.41.10.2:14540", gcs_url="udpout:127.0.0.1:14550")   # Ethernet, through the switch
    link = FcuLink("/dev/ttyACM0", gcs_url="udpout:127.0.0.1:14550")           # USB
    link.open()
    while True:
        for msg in link.poll(0.05):
            ...

Three jobs, and only three:

1. Keep a connection to the CUAV V6X open — reopening it when the USB cable is
   pulled, or the board reboots or goes quiet on Ethernet, rather than dying.
2. Ask for the streams we need at the rates we need (MAV_CMD_SET_MESSAGE_INTERVAL),
   and ask AGAIN when one goes quiet or slows down. A rebooted FCU forgets every
   request; a QGroundControl on the same link can lower a rate under us. Both
   are silent, and both look like "the IMU stopped" unless something checks.
3. Relay, both ways, to a ground station. A USB serial port has exactly one
   owner. If this node owns it, QGroundControl cannot — unless the node passes
   the traffic on. With gcs_url="udpout:127.0.0.1:14550", QGC auto-connects to
   UDP 14550 and works exactly as it did on the cable.

Works on PX4 and ArduPilot alike: both honour SET_MESSAGE_INTERVAL, and the
message set requested here is common to both.

THE V6X ON ETHERNET (since 2026-12-16: V6X -> TP-Link TL-SG1016DE switch -> DGX), url "eth:<V6X IP>:<port>".
PX4 talks MAVLink on its Ethernet port as instance 2 (this V6X, PX4 1.17: MAV_2_CONFIG 1000, UDP 14540 both
ways, MAV_2_BROADCAST 1). It sends to its network's broadcast address until someone speaks to it, then to that
partner; and while no ground station's heartbeat comes in on that port, to the broadcast address as well. So
EthLink, below:
- listens on UDP <port> on all of this machine's addresses: it hears the broadcast, so the V6X is found at
  whatever address it has, as long as this machine has an address on the V6X's network;
- says hello (our heartbeat, once a second) to <V6X IP> until an autopilot speaks: 10.41.10.2 is where PX4 puts
  itself when no DHCP server answers. Only if that address is on one of this machine's own networks: without
  10.41.10.1/24 here (fcu.sh --setup-net), the hello would go out through the Wi-Fi's gateway instead;
- from then on talks only to the address the autopilot spoke from, drops what comes from anywhere else, and drops
  the second copy of each message (unicast + broadcast: the same bytes twice);
- binds without SO_REUSEADDR: a second program on the port fails at once ("in use") instead of quietly taking
  half the V6X's messages.
PX4 keeps its first partner (heard 3 s or more after it started) until it reboots. The local port is fixed, so a
restarted node is that same partner.
"""

from __future__ import annotations

import errno
import fcntl
import ipaddress
import os
import socket
import termios
import threading
import time
from collections import defaultdict, deque
from typing import Callable, Dict, List, Optional, Tuple

# MAVLink 2 parsing, BEFORE pymavlink is imported. Without it pymavlink loads
# the MAVLink 1 dialect, which has no extension fields — and GPS_RAW_INT's
# h_acc, v_acc and alt_ellipsoid are extension fields. The fix still parses;
# its accuracy silently becomes "unknown".
os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

mavlink = mavutil.mavlink

# What we want, and how often. Names are MAVLink message names.
DEFAULT_STREAMS_HZ: Dict[str, float] = {
    "HIGHRES_IMU": 100.0,          # PX4: calibrated accel + gyro, m/s^2 and rad/s
    "ATTITUDE_QUATERNION": 100.0,  # the FCU's own attitude estimate
    "GPS_RAW_INT": 10.0,           # the receiver, before any fusion
    "GLOBAL_POSITION_INT": 10.0,   # the FCU's fused position (for comparison)
    "SYS_STATUS": 2.0,             # battery, sensor health
}

LoggerFn = Callable[[str], None]


def _msg_id(name: str) -> int:
    return getattr(mavlink, f"MAVLINK_MSG_ID_{name}")


def autopilot_name(autopilot: int) -> str:
    try:
        return mavlink.enums["MAV_AUTOPILOT"][autopilot].name.replace("MAV_AUTOPILOT_", "")
    except KeyError:
        return f"autopilot {autopilot}"


def vehicle_type_name(mav_type: int) -> str:
    try:
        return mavlink.enums["MAV_TYPE"][mav_type].name.replace("MAV_TYPE_", "")
    except KeyError:
        return f"type {mav_type}"


def exclusive(conn) -> bool:
    """TIOCEXCL on the serial port just opened: no other program may open it now. QGroundControl
    checks lock files only, so it would open the port too and the two would split the bytes between
    them, garbling both; refused (busy), it connects through the relay on UDP 14550 instead."""
    try:
        fcntl.ioctl(conn.port.fileno(), termios.TIOCEXCL)
        return True
    except (AttributeError, OSError, ValueError):
        return False


# ── The V6X on Ethernet ──────────────────────────────────────────────────────

ETH_PREFIX = "eth:"


def parse_eth_url(url: str) -> Tuple[str, int, int]:
    """"eth:<V6X IP>:<its port>[:<our port>]" -> (ip, port, listen port). The V6X listens on MAV_2_UDP_PRT and
    sends to MAV_2_REMOTE_PRT, both 14540 here, so our port is its port unless said:
    "eth:10.41.10.2:14540" -> ("10.41.10.2", 14540, 14540)."""
    parts = url[len(ETH_PREFIX):].split(":")
    try:
        if len(parts) not in (2, 3):
            raise ValueError
        ipaddress.IPv4Address(parts[0])
        ports = [int(p) for p in parts[1:]]
        if not all(0 < p < 65536 for p in ports):
            raise ValueError
    except ValueError:
        raise ValueError(f"{url}: expected eth:<V6X IP>:<UDP port>, e.g. eth:10.41.10.2:14540") from None
    return parts[0], ports[0], ports[-1]


def local_address_for(ip: str) -> Optional[str]:
    """This machine's own address on ip's network (the /24), or None when ip is reached through a gateway or not
    at all. The source address the kernel would pick for ip; nothing is sent."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((ip, 9))
        src = s.getsockname()[0]
    except OSError:
        return None
    finally:
        s.close()
    return src if ipaddress.IPv4Address(src) in ipaddress.IPv4Network(f"{ip}/24", strict=False) else None


class EthLink(mavutil.mavudp):
    """The V6X on the vehicle Ethernet, as the module's docstring says. A pymavlink connection (fd, mav,
    recv_msg, write, close) like the ones mavutil.mavlink_connection returns."""

    DUP_WINDOW_S = 0.5           # the broadcast copy comes right after the unicast one
    ROUTE_CHECK_S = 5.0          # how often the route to the hello address is looked at again

    def __init__(self, url: str, source_system: int = 1,
                 source_component: int = mavlink.MAV_COMP_ID_ONBOARD_COMPUTER) -> None:
        ip, port, self.listen_port = parse_eth_url(url)
        self.hint = (ip, port)                  # where to say hello
        self.port = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.port.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            self.port.bind(("0.0.0.0", self.listen_port))
        except OSError:
            self.port.close()
            raise
        mavutil.set_close_on_exec(self.port.fileno())
        self.port.setblocking(False)
        # What mavudp's own recv_msg expects to find.
        self.udp_server, self.broadcast, self.last_address, self.timeout = True, False, None, 0
        self.clients, self.clients_last_alive, self.resolved_destination_addr = set(), {}, None
        self.peer: Optional[Tuple[str, int]] = None   # the autopilot's address, once it has spoken
        self.last_src: Optional[Tuple[str, int]] = None
        self.duplicates = 0
        self.ignored: Dict[Tuple[str, int], int] = {}  # datagrams from anywhere but the peer, by sender
        self._recent: deque = deque(maxlen=8)          # (bytes, sender, time) of the last datagrams taken
        self._route_ok, self._route_checked = False, -1e9
        mavutil.mavfile.__init__(self, self.port.fileno(), url, source_system=source_system,
                                 source_component=source_component)

    def recv(self, n=None) -> bytes:
        for _ in range(500):      # bounded: a flood from elsewhere must not hold up the reader
            try:
                data, src = self.port.recvfrom(65535)
            except OSError as e:
                if e.errno in (errno.EAGAIN, errno.EWOULDBLOCK, errno.ECONNREFUSED):
                    return b""
                raise
            if self.peer is not None and src != self.peer:
                if src in self.ignored or len(self.ignored) < 16:
                    self.ignored[src] = self.ignored.get(src, 0) + 1
                continue
            now = time.monotonic()
            if any(d == data and s == src and now - t < self.DUP_WINDOW_S for d, s, t in self._recent):
                self.duplicates += 1
                continue
            self._recent.append((data, src, now))
            self.last_src = src
            return data
        return b""

    def hello_allowed(self) -> bool:
        """The hello address is on one of this machine's own networks (checked every few seconds)."""
        now = time.monotonic()
        if now - self._route_checked >= self.ROUTE_CHECK_S:
            self._route_checked = now
            self._route_ok = local_address_for(self.hint[0]) is not None
        return self._route_ok

    def write(self, buf) -> None:
        to = self.peer or (self.hint if self.hello_allowed() else None)
        if to is None:
            return
        try:
            self.port.sendto(buf, to)
        except OSError:
            pass

    def lock(self) -> bool:
        """From now on, only the sender of the last datagram (the autopilot's heartbeat). True if that is new."""
        if self.last_src is None or self.last_src == self.peer:
            return False
        self.peer = self.last_src
        return True


class FcuLink:
    """The FCU connection, its health, and an optional GCS relay."""

    # Components that are not the autopilot also send HEARTBEAT: gimbals,
    # cameras, a companion computer, QGC itself through the relay. Only the
    # autopilot's says what mode the vehicle is in.
    _AUTOPILOT_COMPONENT = mavlink.MAV_COMP_ID_AUTOPILOT1

    def __init__(
        self,
        url: str,
        baud: int = 921600,
        source_system: int = 1,
        source_component: int = mavlink.MAV_COMP_ID_ONBOARD_COMPUTER,
        gcs_url: str = "",
        streams_hz: Optional[Dict[str, float]] = None,
        heartbeat_timeout_s: float = 3.0,
        reopen_period_s: float = 2.0,
        log: LoggerFn = print,
    ) -> None:
        self.url = url
        self.baud = baud
        self.source_system = source_system
        self.source_component = source_component
        self.gcs_url = gcs_url
        self.streams_hz = dict(DEFAULT_STREAMS_HZ if streams_hz is None else streams_hz)
        self.heartbeat_timeout_s = heartbeat_timeout_s
        self.reopen_period_s = reopen_period_s
        self._log = log

        self.conn = None
        self._retired = None   # the connection just closed, kept until the next one exists (see close())
        self.last_error = ""
        self.gcs = None
        self.target_system = 0
        self.target_component = 0

        # What the autopilot last said about itself.
        self.autopilot = ""
        self.vehicle_type = ""
        self.mode = ""
        self.armed = False
        self.last_heartbeat = 0.0

        # Per-message receive counts, for measured rates.
        self._counts: Dict[str, int] = defaultdict(int)
        self._rates: Dict[str, float] = {}
        self._rate_window_start = time.monotonic()
        self._last_seen: Dict[str, float] = {}
        self._last_request: Dict[str, float] = {}

        # Every write (heartbeat, stream requests, the GCS relay) is under this
        # lock: pymavlink's encoder keeps a sequence counter and the port is one
        # byte stream.
        self._send_lock = threading.Lock()
        self._next_open_attempt = 0.0
        self._next_heartbeat = 0.0
        self._next_stream_check = 0.0
        self.relayed_to_gcs = 0
        self.relayed_from_gcs = 0

    # ── connection ──────────────────────────────────────────────────────────

    @property
    def is_open(self) -> bool:
        return self.conn is not None

    @property
    def connected(self) -> bool:
        """Open AND the autopilot has spoken recently."""
        return self.is_open and (time.monotonic() - self.last_heartbeat) < self.heartbeat_timeout_s

    @property
    def is_eth(self) -> bool:
        return self.url.startswith(ETH_PREFIX)

    def where(self) -> str:
        """Where the V6X is: its address once it has spoken on Ethernet, else the url."""
        c = self.conn
        if isinstance(c, EthLink) and c.peer is not None:
            return f"{c.peer[0]}:{c.peer[1]} (Ethernet)"
        return self.url

    def problem(self) -> str:
        """Why there is no V6X, in words; "" while it talks."""
        if self.connected:
            return ""
        if not self.is_eth:
            return "port not open" if self.conn is None else "no heartbeat"
        try:
            ip, _, port = parse_eth_url(self.url)
        except ValueError as exc:
            return str(exc)
        if self.conn is None:
            return f"UDP {port} not open: {self.last_error or 'not tried yet'}"
        if local_address_for(ip) is None:
            net = ipaddress.IPv4Network(f"{ip}/24", strict=False)
            return (f"this machine has no address on {net}, the V6X's network ({ip}): "
                    f"./scripts/run/module/fcu.sh --setup-net")
        return (f"nothing from the V6X on UDP {port} ({ip}): its power, its Ethernet cable to the switch "
                f"(./scripts/run/module/fcu.sh --find: what is on the wire)")

    def open(self) -> bool:
        now = time.monotonic()
        if now < self._next_open_attempt:
            return False
        self._next_open_attempt = now + self.reopen_period_s
        try:
            kwargs = dict(source_system=self.source_system,
                          source_component=self.source_component,
                          robust_parsing=True, autoreconnect=False)
            if self.is_eth:
                self.conn = EthLink(self.url, source_system=self.source_system,
                                    source_component=self.source_component)
            elif self.url.startswith("/dev/") or self.url.startswith("serial:"):
                device = self.url.split(":", 1)[1] if self.url.startswith("serial:") else self.url
                self.conn = mavutil.mavlink_connection(device, baud=self.baud, **kwargs)
                exclusive(self.conn)
            else:
                self.conn = mavutil.mavlink_connection(self.url, **kwargs)
        except Exception as exc:  # serial.SerialException, OSError, ...
            self.conn = None
            msg = str(exc)
            if "busy" in msg.lower():
                msg += (" — another program has the port open. QGroundControl on"
                        " this machine is the usual one: close it, and reconnect it"
                        " through the relay on UDP 14550 instead.")
            elif isinstance(exc, OSError) and exc.errno == errno.EADDRINUSE:
                msg = (f"UDP {parse_eth_url(self.url)[2]} is in use: another program reads the V6X already "
                       "(the stack's ugv_fcu? its topics have it: ros2 topic echo /diagnostics)")
            if msg != self.last_error:
                self._log(f"cannot open {self.url}: {msg}")
            self.last_error = msg
            return False
        self._retired = None
        self.last_error = ""

        if self.gcs_url and self.gcs is None:
            try:
                self.gcs = mavutil.mavlink_connection(
                    self.gcs_url, source_system=self.source_system,
                    source_component=self.source_component, robust_parsing=True)
                self._log(f"relaying to the ground station at {self.gcs_url}")
            except Exception as exc:
                self.gcs = None
                self._log(f"GCS relay {self.gcs_url} not started: {exc}")

        self._last_request.clear()
        self._log(f"opened {self.url}")
        return True

    def close(self) -> None:
        for c in (self.conn,):
            if c is not None:
                try:
                    c.close()
                except Exception:
                    pass
        # Kept until the next connection is made: px4_setup and compass tell a new connection by id(link.conn),
        # and a new object made after the old one is freed can get the same id.
        self._retired = self.conn or self._retired
        self.conn = None
        self.last_heartbeat = 0.0

    def shutdown(self) -> None:
        self.close()
        if self.gcs is not None:
            try:
                self.gcs.close()
            except Exception:
                pass
            self.gcs = None

    # ── the loop ────────────────────────────────────────────────────────────

    def poll(self, timeout: float = 0.05) -> List:
        """Read what has arrived. Never raises for link trouble; reopens instead."""
        if self.conn is None:
            if not self.open():
                time.sleep(min(timeout, 0.2))
                return []

        out = []
        try:
            msg = self.conn.recv_match(blocking=True, timeout=timeout)
            while msg is not None:
                self._handle(msg, out)
                msg = self.conn.recv_match(blocking=False)
            self._relay_from_gcs()
            self._housekeeping()
        except Exception as exc:  # a pulled USB cable raises OSError/SerialException from read()
            self._log(f"link error on {self.url}: {exc}; reopening")
            self.close()
        return out

    def _handle(self, msg, out: List) -> None:
        mtype = msg.get_type()
        if mtype == "BAD_DATA":
            return
        now = time.monotonic()
        self._counts[mtype] += 1
        self._last_seen[mtype] = now

        if self.gcs is not None:
            try:
                self.gcs.write(msg.get_msgbuf())
                self.relayed_to_gcs += 1
            except Exception:
                pass

        if mtype == "HEARTBEAT" and msg.get_srcComponent() == self._AUTOPILOT_COMPONENT \
                and msg.type != mavlink.MAV_TYPE_GCS:
            if isinstance(self.conn, EthLink) and self.conn.lock():
                self._log(f"V6X on Ethernet at {self.conn.peer[0]}:{self.conn.peer[1]}")
            first = self.target_system == 0
            self.target_system = msg.get_srcSystem()
            self.target_component = msg.get_srcComponent()
            self.last_heartbeat = now
            self.autopilot = autopilot_name(msg.autopilot)
            self.vehicle_type = vehicle_type_name(msg.type)
            self.armed = bool(msg.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            try:
                self.mode = mavutil.mode_string_v10(msg)
            except Exception:
                self.mode = f"custom {msg.custom_mode}"
            if first:
                self._log(f"autopilot {self.autopilot} ({self.vehicle_type}) "
                          f"sys {self.target_system} comp {self.target_component}, "
                          f"mode {self.mode}, {'ARMED' if self.armed else 'disarmed'}")
                self._next_stream_check = 0.0  # ask for streams right away
        out.append(msg)

    def _relay_from_gcs(self) -> None:
        if self.gcs is None:
            return
        for _ in range(200):  # bounded: a flood must not starve the FCU read
            m = self.gcs.recv_msg()
            if m is None:
                break
            if m.get_type() == "BAD_DATA":
                continue
            with self._send_lock:
                self.conn.write(m.get_msgbuf())
            self.relayed_from_gcs += 1

    def _housekeeping(self) -> None:
        now = time.monotonic()

        # On USB a rebooting V6X drops the port and poll() reopens it. On Ethernet the socket stays, so its silence
        # does the same: closed here, reopened on the next poll as a new connection, and px4_setup and the compass
        # check look again after the reboot. The address is learnt again too.
        if self.is_eth and self.last_heartbeat and now - self.last_heartbeat > self.heartbeat_timeout_s:
            self._log(f"the V6X went quiet ({self.heartbeat_timeout_s:.0f} s without a heartbeat): a reboot, or "
                      f"its cable; listening again")
            self.close()
            return

        if now >= self._next_heartbeat:
            self._next_heartbeat = now + 1.0
            with self._send_lock:
                self.conn.mav.heartbeat_send(
                    mavlink.MAV_TYPE_ONBOARD_CONTROLLER, mavlink.MAV_AUTOPILOT_INVALID,
                    0, 0, mavlink.MAV_STATE_ACTIVE)

        window = now - self._rate_window_start
        if window >= 1.0:
            self._rates = {k: v / window for k, v in self._counts.items()}
            self._counts.clear()
            self._rate_window_start = now

        if self.target_system and now >= self._next_stream_check:
            self._next_stream_check = now + 5.0
            self._request_streams(now)

    def _request_streams(self, now: float) -> None:
        for name, hz in self.streams_hz.items():
            if hz <= 0:
                continue
            measured = self._rates.get(name, 0.0)
            asked_recently = (now - self._last_request.get(name, -1e9)) < 4.0
            if measured >= 0.5 * hz or asked_recently:
                continue
            interval_us = int(1e6 / hz)
            with self._send_lock:
                self.conn.mav.command_long_send(
                    self.target_system, self.target_component,
                    mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                    _msg_id(name), interval_us, 0, 0, 0, 0, 0)
            self._last_request[name] = now

    def send(self, fn) -> bool:
        """fn(mav) under the write lock, mav = pymavlink's encoder for the FCU. False if not open."""
        if self.conn is None:
            return False
        try:
            with self._send_lock:
                fn(self.conn.mav)
            return True
        except Exception as exc:
            self._log(f"send to {self.url} failed: {exc}")
            return False

    # ── health ──────────────────────────────────────────────────────────────

    def rates(self) -> Dict[str, float]:
        """Messages per second over the last full second, by type."""
        return dict(self._rates)

    def age(self, mtype: str) -> float:
        """Seconds since `mtype` last arrived; inf if never."""
        t = self._last_seen.get(mtype)
        return float("inf") if t is None else time.monotonic() - t
