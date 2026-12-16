"""The V6X on Ethernet (link.py's EthLink and FcuLink with an eth: url) against a pretend PX4 on loopback.

    python3 -m pytest ugv/src/high_level/sensing/ugv_fcu/test/test_link_eth.py -q
    python3 ugv/src/high_level/sensing/ugv_fcu/test/test_link_eth.py      # no pytest

The pretend PX4 does what PX4 1.17 does on its Ethernet port: every message twice (to its partner and to the
broadcast address, which land on the same socket here), the heartbeat once a second, and a reboot (silence).
Loopback only: nothing leaves this machine.
"""

import errno
import os
import socket
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
os.environ.setdefault("MAVLINK20", "1")

from pymavlink import mavutil  # noqa: E402

from ugv_fcu.link import EthLink, FcuLink, local_address_for, parse_eth_url  # noqa: E402

mavlink = mavutil.mavlink


def free_port() -> int:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


class _Out:
    """pymavlink's encoder writes into this; we take the bytes of one message."""

    def __init__(self):
        self.buf = b""

    def write(self, b):
        self.buf = bytes(b)


class FakePx4:
    """A V6X's MAVLink on UDP: sends from its own socket to `to`, each message twice; records what it gets."""

    def __init__(self, to, sysid=1, compid=1, ip="127.0.0.1", hb_period=1.0):
        self.hb_period = hb_period
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((ip, 0))
        self.sock.settimeout(0.01)
        self.addr = self.sock.getsockname()
        self.to = to
        self.out = _Out()
        self.mav = mavlink.MAVLink(self.out, srcSystem=sysid, srcComponent=compid)
        self.got = []                  # (message type, from)
        self.silent = False
        self._stop = False
        self.thread = threading.Thread(target=self._run, daemon=True)

    def send(self, msg, twice=True):
        self.mav.send(msg)
        for _ in range(2 if twice else 1):
            self.sock.sendto(self.out.buf, self.to)

    def heartbeat(self):
        return mavlink.MAVLink_heartbeat_message(mavlink.MAV_TYPE_GROUND_ROVER, mavlink.MAV_AUTOPILOT_PX4, 0, 0,
                                                 mavlink.MAV_STATE_STANDBY, 3)

    def imu(self, t_us):
        return mavlink.MAVLink_highres_imu_message(t_us, 0.0, 0.0, -9.8, 0.0, 0.0, 0.0, 0.2, 0.0, 0.4,
                                                   1013.0, 0.0, 0.0, 25.0, 0)

    def _run(self):
        rx = mavlink.MAVLink(None)
        rx.robust_parsing = True
        t0, next_hb = time.monotonic(), 0.0
        while not self._stop:
            now = time.monotonic() - t0
            if not self.silent:
                if now >= next_hb:
                    next_hb = now + self.hb_period
                    self.send(self.heartbeat())
                self.send(self.imu(int(now * 1e6)))        # ~50 Hz: the loop's 20 ms
            try:
                data, src = self.sock.recvfrom(65535)
                for m in rx.parse_buffer(data) or []:
                    self.got.append((m.get_type(), src))
            except socket.timeout:
                pass
            time.sleep(0.01)

    def start(self):
        self.thread.start()
        return self

    def stop(self):
        self._stop = True
        self.thread.join(1.0)
        self.sock.close()


def poll_for(link, seconds):
    out, end = [], time.monotonic() + seconds
    while time.monotonic() < end:
        out += link.poll(0.02)
    return out


def test_parse_url():
    assert parse_eth_url("eth:10.41.10.2:14540") == ("10.41.10.2", 14540, 14540)
    assert parse_eth_url("eth:10.41.10.2:14540:14550") == ("10.41.10.2", 14540, 14550)
    for bad in ("eth:10.41.10:14540", "eth:10.41.10.2", "eth:10.41.10.2:0", "eth:x:1", "eth:1.2.3.4:5:6:7"):
        try:
            parse_eth_url(bad)
        except ValueError:
            continue
        raise AssertionError(f"{bad} parsed")


def test_route_check():
    assert local_address_for("127.0.0.1") == "127.0.0.1"
    assert local_address_for("203.0.113.7") is None        # TEST-NET-3: through a gateway, or no route at all


def test_ethlink_dedup_lock_and_foreign():
    ours = free_port()
    px4 = FakePx4(("127.0.0.1", ours))
    link = EthLink(f"eth:127.0.0.1:{px4.addr[1]}:{ours}")
    try:
        # Before it has spoken, our bytes go to the hello address: the pretend PX4.
        link.write(b"hello")
        px4.sock.settimeout(1.0)
        data, src = px4.sock.recvfrom(100)
        assert data == b"hello" and src[1] == ours

        # A message twice (unicast + broadcast) is taken once.
        px4.send(px4.heartbeat())
        time.sleep(0.05)
        m = link.recv_msg()
        assert m is not None and m.get_type() == "HEARTBEAT"
        assert link.recv_msg() is None and link.duplicates == 1

        # Locked onto the autopilot: another sender is dropped, we talk only to the autopilot.
        assert link.lock() and link.peer == px4.addr and not link.lock()
        other = FakePx4(("127.0.0.1", ours), sysid=7)
        other.send(other.heartbeat(), twice=False)
        time.sleep(0.05)
        assert link.recv_msg() is None and link.ignored == {other.addr: 1}
        other.sock.close()

        # A new message from the autopilot is taken.
        px4.send(px4.imu(1000), twice=False)
        time.sleep(0.05)
        assert link.recv_msg().get_type() == "HIGHRES_IMU"
    finally:
        link.close()
        px4.sock.close()


def test_second_program_on_the_port_fails():
    ours = free_port()
    first = EthLink(f"eth:127.0.0.1:9:{ours}")
    try:
        try:
            EthLink(f"eth:127.0.0.1:9:{ours}")
        except OSError as exc:
            assert exc.errno == errno.EADDRINUSE
        else:
            raise AssertionError("bound twice")
        said = []
        link = FcuLink(f"eth:127.0.0.1:9:{ours}", log=said.append)
        assert not link.open() and "in use" in link.last_error and "in use" in link.problem()
    finally:
        first.close()


def test_no_hello_through_a_gateway():
    """No address on the V6X's network here: nothing is sent at all (it would go out through the gateway)."""
    link = EthLink(f"eth:203.0.113.7:{free_port()}:{free_port()}")
    try:
        assert not link.hello_allowed()
        link.write(b"x")                    # a no-op, no exception
        said = []
        fcu = FcuLink(f"eth:203.0.113.7:9:{free_port()}", log=said.append)
        fcu.open()
        assert "no address on 203.0.113.0/24" in fcu.problem() and "--setup-net" in fcu.problem()
        fcu.shutdown()
    finally:
        link.close()


def test_fculink_end_to_end_and_reboot():
    ours = free_port()
    px4 = FakePx4(("127.0.0.1", ours), hb_period=0.2).start()
    said = []
    link = FcuLink(f"eth:127.0.0.1:{px4.addr[1]}:{ours}", heartbeat_timeout_s=0.6, reopen_period_s=0.2,
                   streams_hz={"HIGHRES_IMU": 50.0}, log=said.append)
    try:
        msgs = poll_for(link, 2.5)
        assert link.connected and link.problem() == ""
        assert link.where() == f"127.0.0.1:{px4.addr[1]} (Ethernet)"
        assert any("V6X on Ethernet at 127.0.0.1" in s for s in said)
        imu = [m for m in msgs if m.get_type() == "HIGHRES_IMU"]
        # every message came twice; each is taken once: the rate is the sender's (~50 Hz at most), not double
        assert 0 < link.rates().get("HIGHRES_IMU", 0) <= 60, link.rates()
        assert link.conn.duplicates >= len(imu) - 2
        got = {t for t, _ in px4.got}
        assert "HEARTBEAT" in got, px4.got[:5]              # we said hello, then kept talking to it
        assert all(src[1] == ours for _, src in px4.got)     # from our fixed port: PX4's partner stays valid

        # The V6X reboots: silence, then it talks again. A new connection, so px4_setup checks again.
        first_conn = id(link.conn)
        px4.silent = True
        poll_for(link, 1.2)
        assert any("went quiet" in s for s in said)
        px4.silent = False
        poll_for(link, 1.5)
        assert link.connected and id(link.conn) != first_conn
    finally:
        link.shutdown()
        px4.stop()


if __name__ == "__main__":
    n = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            n += 1
            print(f"ok  {name}")
    print(f"{n} passed")
