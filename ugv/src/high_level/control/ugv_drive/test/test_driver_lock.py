"""ugv_drive/driver_lock.py: one console is the driver (D), the others subscribers (S) (2026-12-17).

    python3 -m pytest ugv/src/high_level/control/ugv_drive/test/test_driver_lock.py -q
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ugv_drive.driver_lock import DriverLock  # noqa: E402


def test_nobody_drives_at_first():
    lk = DriverLock()
    assert lk.holder(0.0) == "" and lk.status(0.0) is None


def test_the_first_claim_wins_the_second_is_refused():
    lk = DriverLock(timeout_s=5)
    ok, why = lk.request("claim", "tab", "Galaxy Tab", 0.0)
    assert ok and "Galaxy Tab is the driver" in why
    ok, why = lk.request("claim", "poco", "POCO X7", 1.0)
    assert not ok and "Galaxy Tab is the driver" in why and lk.holder(1.0) == "tab"
    s = lk.status(2.0)
    assert s["id"] == "tab" and s["name"] == "Galaxy Tab" and s["age_s"] == 2.0


def test_beats_keep_it_and_say_nothing():
    lk = DriverLock(timeout_s=5)
    lk.request("claim", "tab", "Galaxy Tab", 0.0)
    for t in range(1, 30):
        assert lk.request("beat", "tab", "Galaxy Tab", float(t)) == (True, "")
    assert lk.holder(29.0) == "tab"
    assert not lk.request("claim", "poco", "POCO X7", 29.5)[0]


def test_release_frees_it_for_another():
    lk = DriverLock()
    lk.request("claim", "tab", "Galaxy Tab", 0.0)
    assert lk.request("release", "poco", "POCO X7", 1.0) == (False, "")        # not the driver: nothing
    ok, why = lk.request("release", "tab", "Galaxy Tab", 1.0)
    assert ok and "let go" in why and lk.holder(1.0) == ""
    assert lk.request("claim", "poco", "POCO X7", 1.5)[0] and lk.holder(1.5) == "poco"


def test_a_silent_driver_loses_it_after_the_timeout():
    lk = DriverLock(timeout_s=5)
    lk.request("claim", "tab", "Galaxy Tab", 0.0)
    assert lk.holder(5.0) == "tab"
    assert lk.holder(5.1) == "" and lk.status(5.1) is None
    assert lk.request("claim", "poco", "POCO X7", 6.0)[0]
    ok, why = lk.request("beat", "tab", "Galaxy Tab", 7.0)                    # its link came back: too late
    assert not ok and "POCO X7 is the driver" in why


def test_a_driver_back_before_anyone_else_keeps_it():
    lk = DriverLock(timeout_s=5)
    lk.request("claim", "tab", "Galaxy Tab", 0.0)
    ok, why = lk.request("beat", "tab", "Galaxy Tab", 9.0)                   # silent 9 s, nobody claimed
    assert ok and lk.holder(9.0) == "tab"


def test_a_claim_needs_an_id_and_a_known_op():
    lk = DriverLock()
    assert not lk.request("claim", "", "x", 0.0)[0]
    ok, why = lk.request("steal", "tab", "x", 0.0)
    assert not ok and "unknown op" in why


if __name__ == "__main__":
    import pytest
    raise SystemExit(pytest.main([__file__, "-q"]))
