"""ugv_fcu/compass.py: the heading from the NEO 3's compass, not the V6X's internal one (2026-12-14)."""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ugv_fcu.compass import Compasses, describe, device, mags, plan  # noqa: E402
from ugv_fcu.px4_setup import encode  # noqa: E402

# what the V6X had: two internal (ROT -1), the NEO 3's external one on I2C (ROT 0) at a LOWER priority
V6X = {"CAL_MAG0_ID": 396809, "CAL_MAG0_PRIO": 75, "CAL_MAG0_ROT": -1,      # internal
       "CAL_MAG1_ID": 197644, "CAL_MAG1_PRIO": 75, "CAL_MAG1_ROT": -1,      # internal
       "CAL_MAG2_ID": 528137, "CAL_MAG2_PRIO": 50, "CAL_MAG2_ROT": 0,       # external (NEO 3)
       "CAL_MAG3_ID": 0, "CAL_MAG3_PRIO": 0, "CAL_MAG3_ROT": -1, "EKF2_MAG_TYPE": 0}


def test_device_id_decodes_bus_and_address():
    assert device((0x0E << 8) | (1 << 3) | 1).startswith("I2C bus 1 0x0e")


def test_internal_and_external_told_apart_by_rotation():
    ms = mags(V6X)
    assert [m["external"] for m in ms] == [False, False, True]
    assert "heading from #0 (internal)" in describe(V6X)


def test_plan_uses_only_the_external_compass():
    assert plan(V6X) == {"CAL_MAG0_PRIO": 0, "CAL_MAG1_PRIO": 0}
    done = dict(V6X, CAL_MAG0_PRIO=0, CAL_MAG1_PRIO=0)
    assert plan(done) == {} and "heading from #2 (external)" in describe(done)


def test_the_v6x_as_it_was_on_dec_8_needs_nothing():
    """QGC's log of 2026-12-08: the internal one off, the NEO 3 over CAN in use."""
    dec8 = {"CAL_MAG0_ID": 466977, "CAL_MAG0_PRIO": 0, "CAL_MAG0_ROT": -1,
            "CAL_MAG1_ID": 8944899, "CAL_MAG1_PRIO": 75, "CAL_MAG1_ROT": 0}
    assert plan(dec8) == {} and "heading from #1 (external)" in describe(dec8) and "CAN" in describe(dec8)


def test_no_external_compass_changes_nothing():
    internal_only = {k: v for k, v in V6X.items() if not k.startswith("CAL_MAG2")}
    assert plan(internal_only) == {}


class _Msg:
    def __init__(self, kind, **kw):
        self._kind = kind
        self.__dict__.update(kw)

    def get_type(self):
        return self._kind


class _Mav:
    def __init__(self, link):
        self.link = link

    def param_request_read_send(self, sys_, comp, name, idx):
        self.link.requests.append(name.decode())

    def param_set_send(self, sys_, comp, name, value, ptype):
        self.link.sets.append(name.decode())
        self.link.px4[name.decode()] = value, ptype

    def command_long_send(self, sys_, comp, cmd, conf, *params):
        self.link.commands.append((cmd, params[0]))


class _Link:
    def __init__(self, armed=False):
        self.conn, self.target_system, self.target_component, self.armed = object(), 1, 1, armed
        self.requests, self.sets, self.commands, self.px4 = [], [], [], {}
        self.mav = _Mav(self)

    def send(self, fn):
        fn(self.mav)
        return True


def _answer(c, link, values):
    for name in list(link.requests):
        v = values.get(name)
        if v is not None:
            val, ptype = encode(v, True)
            c.feed(_Msg("PARAM_VALUE", param_id=name, param_value=val, param_type=ptype))
    link.requests.clear()


def test_reads_sets_the_external_only_and_reboots_once():
    t = [0.0]
    link = _Link()
    logs = []
    c = Compasses(link, log=logs.append, clock=lambda: t[0])
    for _ in range(3):
        c.tick()
        _answer(c, link, V6X)
        t[0] += 2.5
    assert c.state == "setting" and "internal" in c.summary
    for _ in range(3):
        c.tick()
        for name in list(link.sets):                      # the V6X echoes what it took
            val, ptype = link.px4[name]
            c.feed(_Msg("PARAM_VALUE", param_id=name, param_value=val, param_type=ptype))
        link.sets.clear()
        t[0] += 2.5
    assert c.state == "done"
    assert [cmd for cmd, _ in link.commands] == [246]     # one reboot
    assert "heading from #2 (external)" in c.summary


def test_armed_v6x_is_left_alone_and_quick_cal_refused():
    t = [0.0]
    link = _Link(armed=True)
    c = Compasses(link, log=lambda s: None, clock=lambda: t[0])
    for _ in range(3):
        c.tick()
        _answer(c, link, V6X)
        t[0] += 2.5
    assert c.state == "done" and not link.sets and not link.commands
    assert c.quick_cal(108.0) is False


def test_quick_cal_sends_the_fixed_heading_command():
    link = _Link()
    c = Compasses(link, log=lambda s: None)
    assert c.quick_cal(108.0)
    assert link.commands == [(42006, 108.0)]


def test_quick_cal_says_how_it_went():
    """on_cal (2026-12-17): fcu_node publishes it on /ugv/fcu/mag_cal for the console and the mission's check."""
    t = [100.0]
    said = []
    link = _Link()
    c = Compasses(link, log=lambda s: None, clock=lambda: t[0], on_cal=lambda st, tx: said.append((st, tx)))
    assert c.quick_cal(108.0)
    c.feed(_Msg("COMMAND_ACK", command=42006, result=0))
    c.feed(_Msg("STATUSTEXT", text="[cal] calibration done: mag"))
    assert [s for s, _ in said] == ["sent", "accepted", "done"]
    said.clear()
    c.feed(_Msg("COMMAND_ACK", command=42006, result=1))
    assert said == [("refused", "the V6X refused it: temporarily rejected (armed or busy)")]
    said.clear()
    c.feed(_Msg("STATUSTEXT", text="GPS required for mag quick cal"))
    assert said == [("failed", "GPS required for mag quick cal")]
    said.clear()
    t[0] += 60.0                                        # long after: the V6X's words are not its answer
    c.feed(_Msg("STATUSTEXT", text="[cal] calibration failed: mag"))
    assert said == []


def test_quick_cal_refusals_are_said():
    said = []
    link = _Link(armed=True)
    c = Compasses(link, log=lambda s: None, on_cal=lambda st, tx: said.append((st, tx)))
    assert c.quick_cal(10.0) is False and said[-1][0] == "refused" and "ARMED" in said[-1][1]
    link.conn = None
    assert c.quick_cal(10.0) is False and "no V6X" in said[-1][1]
