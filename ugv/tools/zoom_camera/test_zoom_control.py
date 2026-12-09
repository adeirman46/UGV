"""zoom_control.py against test_onvif_cam.py's fake camera on localhost. No camera, no ROS.

    python3 ugv/tools/zoom_camera/test_zoom_control.py        (host: standard library only)
    python3 -m pytest ugv/tools/zoom_camera -q                (container)
"""

from __future__ import annotations

import datetime as dt
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import zoom_control as zc  # noqa: E402
from test_onvif_cam import FakeCamera  # noqa: E402

FAST = dict(deadman_s=0.5, keepalive_s=0.2, move_timeout_s=1.0, wide_s=0.6, poll_s=0.05)


def wait_for(cond, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return cond()


class Base(unittest.TestCase):
    password = "123456"

    def setUp(self):
        self.cam = FakeCamera(password="123456")
        self.logs: list[str] = []
        self.session = zc.OnvifSession("127.0.0.1", self.cam.port, "admin", self.password, timeout=2.0,
                                       log=self.logs.append)
        self.ctl = zc.ZoomControl(self.session, 1, self.logs.append, **FAST)
        self.ctl.start()

    def tearDown(self):
        self.ctl.stop()
        self.cam.close()

    def hold(self, cmd, secs, every=0.1):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            self.assertEqual(self.ctl.command(cmd), "")
            time.sleep(every)


class Zoom(Base):
    def test_hold_then_release(self):
        self.hold({"zoom": 0.5}, 0.7)
        self.assertEqual(self.cam.velocity, 0.5)
        self.assertEqual(self.ctl.state()["moving"], "in")
        # held 0.7 s with a 0.2 s keep-alive: the first ContinuousMove and at least two more, each with a Timeout
        moves = [t for t in self.cam.timeouts if t]
        self.assertGreaterEqual(len(moves), 3)
        self.assertEqual(moves[0], "PT1S")
        self.assertEqual(self.ctl.command({"zoom": 0}), "")
        self.assertTrue(wait_for(lambda: self.cam.stops == 1))
        self.assertEqual(self.cam.velocity, 0.0)
        self.assertEqual(self.ctl.state()["moving"], "")
        self.assertTrue(self.ctl.state()["ok"])

    def test_reversing_needs_no_stop(self):
        self.hold({"zoom": 1}, 0.3)
        self.hold({"zoom": -1}, 0.3)
        self.assertEqual(self.cam.velocity, -1.0)
        self.assertEqual(self.cam.stops, 0)

    def test_deadman_stops_a_zoom_the_console_stopped_repeating(self):
        self.ctl.command({"zoom": -1})
        self.assertTrue(wait_for(lambda: self.cam.velocity == -1.0))
        t0 = time.monotonic()
        self.assertTrue(wait_for(lambda: self.cam.stops == 1))
        self.assertGreaterEqual(time.monotonic() - t0, 0.3)          # not before the deadman
        self.assertTrue(any("no word from the console" in m for m in self.logs))

    def test_wide_runs_out_then_stops(self):
        self.ctl.command({"wide": True})
        self.assertTrue(wait_for(lambda: self.cam.velocity == -1.0))
        self.assertTrue(self.ctl.state()["wide"])
        self.assertTrue(wait_for(lambda: self.cam.stops == 1, 2.0))
        self.assertFalse(self.ctl.state()["wide"])
        # it ran for wide_s, kept alive past the 0.5 s deadman, with no console repeating it
        self.assertGreaterEqual(len([t for t in self.cam.timeouts if t]), 3)

    def test_a_zoom_ends_wide(self):
        self.ctl.command({"wide": True})
        self.assertTrue(wait_for(lambda: self.cam.velocity == -1.0))
        self.hold({"zoom": 0.4}, 0.3)
        self.assertEqual(self.cam.velocity, 0.4)
        self.assertFalse(self.ctl.state()["wide"])

    def test_stop_stops_everything(self):
        self.ctl.command({"zoom": 1, "focus": 0.5})
        self.assertTrue(wait_for(lambda: self.cam.velocity == 1.0 and self.cam.focus_moves))
        self.ctl.command({"stop": True})
        self.assertTrue(wait_for(lambda: self.cam.stops == 1 and self.cam.focus_stops == 1))

    def test_stop_on_the_way_out(self):
        self.ctl.command({"zoom": 1})
        self.assertTrue(wait_for(lambda: self.cam.velocity == 1.0))
        self.ctl.stop()
        self.assertEqual(self.cam.velocity, 0.0)
        self.assertEqual(self.cam.stops, 1)


class Focus(Base):
    def test_near_far_and_stop(self):
        self.hold({"focus": -0.3}, 0.3)
        self.assertEqual(self.cam.focus_moves, [-0.3])
        self.assertEqual(self.ctl.state()["focusing"], "near")
        self.hold({"focus": 0.6}, 0.3)
        self.assertEqual(self.cam.focus_moves, [-0.3, 0.6])
        self.ctl.command({"focus": 0})
        self.assertTrue(wait_for(lambda: self.cam.focus_stops == 1))
        self.assertEqual(self.ctl.state()["focusing"], "")

    def test_deadman(self):
        self.ctl.command({"focus": 0.5})
        self.assertTrue(wait_for(lambda: self.cam.focus_moves == [0.5]))
        self.assertTrue(wait_for(lambda: self.cam.focus_stops == 1))


class Position(Base):
    def test_a_position_that_moves_is_shown(self):
        self.ctl.watched = True
        self.assertTrue(wait_for(lambda: self.ctl.state()["state"] == "ready"))
        time.sleep(0.2)                                               # polled a few times: always 0.0
        self.assertIsNone(self.ctl.state()["zoom"])                   # one value: not yet known to be real
        self.cam.zoom = 0.4
        self.assertTrue(wait_for(lambda: self.ctl.state()["zoom"] == 0.4))

    def test_a_position_that_never_moves_is_not(self):
        """The vehicle's camera: GetStatus says 0 whatever the lens does. Stop asking after a while of zooming."""
        self.ctl.watched = True
        self.hold({"zoom": 1}, 0.6, every=0.05)
        self.assertTrue(self.ctl._no_position)
        self.assertIsNone(self.ctl.state()["zoom"])
        polls = self.cam.ops.count("GetStatus")
        time.sleep(0.3)
        self.assertEqual(self.cam.ops.count("GetStatus"), polls)

    def test_not_watched_not_polled(self):
        time.sleep(0.3)
        self.assertNotIn("GetStatus", self.cam.ops)
        self.assertEqual(self.cam.ops, [])                            # nobody asked: not even a login


class Login(unittest.TestCase):
    def test_refused_login_is_held(self):
        cam = FakeCamera(password="secret")
        try:
            session = zc.OnvifSession("127.0.0.1", cam.port, "admin", "wrong", timeout=2.0)
            ctl = zc.ZoomControl(session, 1, **FAST)
            ctl.watched = True
            ctl.start()
            self.assertTrue(wait_for(lambda: ctl.state()["state"] == "login refused"))
            st = ctl.state()
            self.assertFalse(st["ok"])
            self.assertIn("refused", st["error"])
            tries = cam.ops.count("GetCapabilities")
            self.assertEqual(tries, 1)
            ctl.command({"zoom": 1})                                  # a command does not buy another try
            time.sleep(0.5)
            self.assertEqual(cam.ops.count("GetCapabilities"), tries)
            ctl.stop()
        finally:
            cam.close()

    def test_factory_passwords_when_none_is_set(self):
        cam = FakeCamera(password="")                                  # "123456 or none": here, none
        try:
            session = zc.OnvifSession("127.0.0.1", cam.port, timeout=2.0)
            ctl = zc.ZoomControl(session, 1, **FAST)
            ctl.start()
            ctl.command({"zoom": 0.5})
            self.assertTrue(wait_for(lambda: cam.velocity == 0.5))
            self.assertEqual(session.get().password, "")
            ctl.stop()
        finally:
            cam.close()

    def test_a_password_that_is_set_gets_no_guesses(self):
        cam = FakeCamera(password="123456")
        try:
            session = zc.OnvifSession("127.0.0.1", cam.port, "admin", "", timeout=2.0)   # set, and empty
            ctl = zc.ZoomControl(session, 1, **FAST)
            ctl.watched = True
            ctl.start()
            self.assertTrue(wait_for(lambda: ctl.state()["state"] == "login refused"))
            self.assertEqual(cam.ops.count("GetCapabilities"), 1)    # '' only, not the factory one too
            ctl.stop()
        finally:
            cam.close()

    def test_a_camera_that_rebooted_is_followed(self):
        """A rebooted camera starts its clock over, and the login's timestamps stop passing: read it again."""
        cam = FakeCamera(password="123456")
        try:
            session = zc.OnvifSession("127.0.0.1", cam.port, "admin", "123456", timeout=2.0, resync_s=0.2)
            ctl = zc.ZoomControl(session, 1, **FAST)
            ctl.start()
            ctl.command({"zoom": 0.5})
            self.assertTrue(wait_for(lambda: cam.velocity == 0.5))
            ctl.command({"zoom": 0})
            self.assertTrue(wait_for(lambda: cam.stops == 1))
            time.sleep(0.3)
            cam.started -= dt.timedelta(hours=1)                     # its clock: an hour on from the one we know
            ctl.command({"zoom": -0.5})
            self.assertTrue(wait_for(lambda: cam.velocity == -0.5))
            self.assertEqual(ctl.state()["state"], "ready")
            self.assertEqual(cam.ops.count("GetSystemDateAndTime"), 2)   # the login's, and the one read again
            self.assertEqual(cam.ops.count("GetCapabilities"), 1)        # no new login for it
            ctl.stop()
        finally:
            cam.close()

    def test_a_password_changed_under_us_is_held(self):
        cam = FakeCamera(password="123456")
        try:
            session = zc.OnvifSession("127.0.0.1", cam.port, "admin", "123456", timeout=2.0, resync_s=0.2)
            ctl = zc.ZoomControl(session, 1, **FAST)
            ctl.start()
            ctl.command({"zoom": 0.5})
            self.assertTrue(wait_for(lambda: cam.velocity == 0.5))
            time.sleep(0.3)
            cam.password = "changed"
            self.hold({"zoom": -0.5}, 0.2, ctl)
            self.assertTrue(wait_for(lambda: ctl.state()["state"] == "login refused"))
            sent = cam.ops.count("ContinuousMove")
            self.hold({"zoom": -0.5}, 0.6, ctl)                       # held: nothing more reaches the camera
            self.assertEqual(cam.ops.count("ContinuousMove"), sent)
            self.assertEqual(cam.ops.count("GetCapabilities"), 1)
            self.assertIn("next try in", ctl.state()["error"])
            ctl.stop()
        finally:
            cam.close()

    def hold(self, cmd, secs, ctl):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            ctl.command(cmd)
            time.sleep(0.1)

    def test_unreachable(self):
        session = zc.OnvifSession("127.0.0.1", 9, "admin", "x", timeout=0.5)   # discard port: nobody there
        ctl = zc.ZoomControl(session, 1, **FAST)
        ctl.watched = True
        ctl.start()
        self.assertTrue(wait_for(lambda: ctl.state()["state"] == "unreachable"))
        self.assertFalse(ctl.state()["ok"])
        ctl.stop()


class Commands(unittest.TestCase):
    def test_bad_commands_are_said_not_sent(self):
        ctl = zc.ZoomControl(zc.OnvifSession("127.0.0.1", 9), 1)
        self.assertIn("JSON object", ctl.command("zoom in"))
        self.assertIn("numbers", ctl.command({"zoom": "fast"}))
        self.assertIn("numbers", ctl.command({"focus": float("nan")}))
        self.assertIn("nothing to do", ctl.command({"pan": 1}))
        self.assertEqual(ctl.command({"zoom": 5}), "")                 # clamped, not refused
        self.assertEqual(ctl._zoom, 1.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
