"""px4_setup against a pretend PX4: what is written, and when the V6X is rebooted.

    python3 -m pytest ugv/src/high_level/sensing/ugv_fcu/test/test_px4_setup.py -q
    python3 ugv/src/high_level/sensing/ugv_fcu/test/test_px4_setup.py      # no pytest
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
os.environ.setdefault("MAVLINK20", "1")

from pymavlink import mavutil  # noqa: E402

from ugv_fcu.px4_setup import Px4Setup, decode, encode  # noqa: E402

mavlink = mavutil.mavlink


class FakePx4:
    """Answers PARAM_REQUEST_READ / PARAM_SET the way PX4 does (integers bytewise), counts reboots."""

    def __init__(self, params, armed=False):
        self.params, self.armed = dict(params), armed
        self.outbox, self.sets, self.reboots = [], [], 0

    def _value(self, name):
        v = self.params[name]
        f, t = encode(v, True)
        return mavlink.MAVLink_param_value_message(name.encode(), f, t, len(self.params), 0)

    # the encoder calls px4_setup makes
    def param_request_read_send(self, sysid, compid, name, index):
        name = name.decode()
        if name in self.params:
            self.outbox.append(self._value(name))

    def param_set_send(self, sysid, compid, name, value, ptype):
        name = name.decode()
        if name in self.params:
            self.params[name] = decode(value, ptype)
            self.sets.append(name)
            self.outbox.append(self._value(name))

    def command_long_send(self, sysid, compid, command, conf, *params):
        if command == mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN and params[0] == 1:
            self.reboots += 1


class FakeLink:
    def __init__(self, px4):
        self.px4, self.conn = px4, object()
        self.target_system, self.target_component, self.autopilot = 1, 1, "PX4"
        self.armed = px4.armed

    def send(self, fn):
        fn(self.px4)
        return True

    def reconnect(self):          # what the board's reboot looks like to the link
        self.conn = object()


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def run(setup, link, clock, seconds=15.0):
    while clock.t < seconds:
        setup.tick()
        while link.px4.outbox:
            setup.feed(link.px4.outbox.pop(0))      # built from bytes, as pymavlink parses the wire
        clock.t += 0.25
        if setup.state == "done":
            return


def test_wrong_values_are_set_and_the_board_rebooted_once():
    px4 = FakePx4({"SYS_HAS_GPS": 0, "EKF2_GPS_CTRL": 0, "GPS_SAT_INFO": 0})
    link, clock, said = FakeLink(px4), Clock(), []
    setup = Px4Setup(link, log=said.append, clock=clock)
    run(setup, link, clock)
    assert px4.params == {"SYS_HAS_GPS": 1, "EKF2_GPS_CTRL": 7, "GPS_SAT_INFO": 1}
    assert sorted(setup.changed) == ["EKF2_GPS_CTRL", "GPS_SAT_INFO", "SYS_HAS_GPS"]
    assert px4.reboots == 1 and setup.rebooted
    # the board comes back: checked again, nothing to do, no second reboot
    link.reconnect()
    clock.t = 0.0
    px4.sets.clear()
    run(setup, link, clock)
    assert setup.state == "done" and px4.sets == [] and px4.reboots == 1
    assert "as needed" in setup.summary


def test_right_values_are_left_alone():
    px4 = FakePx4({"SYS_HAS_GPS": 1, "EKF2_GPS_CTRL": 7, "GPS_SAT_INFO": 1})
    link, clock = FakeLink(px4), Clock()
    setup = Px4Setup(link, log=lambda s: None, clock=clock)
    run(setup, link, clock)
    assert setup.state == "done" and px4.sets == [] and px4.reboots == 0


def test_a_parameter_the_firmware_lacks_is_skipped():
    px4 = FakePx4({"SYS_HAS_GPS": 1, "EKF2_GPS_CTRL": 0})          # no GPS_SAT_INFO
    link, clock, said = FakeLink(px4), Clock(), []
    setup = Px4Setup(link, log=said.append, clock=clock)
    run(setup, link, clock)
    assert setup.state == "done" and px4.params["EKF2_GPS_CTRL"] == 7
    assert setup.missing == ["GPS_SAT_INFO"] and px4.reboots == 0      # EKF2_GPS_CTRL needs none
    assert any("GPS_SAT_INFO" in s and "skipped" in s for s in said)


def test_armed_is_never_rebooted():
    px4 = FakePx4({"SYS_HAS_GPS": 0, "EKF2_GPS_CTRL": 7, "GPS_SAT_INFO": 1}, armed=True)
    link, clock, said = FakeLink(px4), Clock(), []
    setup = Px4Setup(link, log=said.append, clock=clock)
    run(setup, link, clock)
    assert px4.params["SYS_HAS_GPS"] == 1 and px4.reboots == 0
    assert any("ARMED" in s for s in said)


def test_not_px4_is_left_alone():
    px4 = FakePx4({"SYS_HAS_GPS": 0})
    link, clock = FakeLink(px4), Clock()
    link.autopilot = "ARDUPILOTMEGA"
    setup = Px4Setup(link, log=lambda s: None, clock=clock)
    run(setup, link, clock)
    assert setup.state == "done" and px4.sets == [] and "not PX4" in setup.summary


if __name__ == "__main__":
    n = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            n += 1
            print(f"ok  {name}")
    print(f"{n} passed")
