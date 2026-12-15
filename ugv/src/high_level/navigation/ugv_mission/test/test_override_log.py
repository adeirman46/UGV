"""ugv_mission.override_log: the record of an operator's override of AUTO, and what it leaves on disk."""

import json
import os
import sys
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ugv_mission.override_log import (LOG_HEAD, OverrideRecord, PreRoll, Sample, append_log, path_points,  # noqa: E402
                                      save, track_csv)


def _rec(**kw):
    r = OverrideRecord(id="ovabc", wall=1797300000.0, mono=100.0, trigger="stick", console="apk")
    r.context = {"mission": {"state": "RUNNING", "vehicle": {"fix": True, "lat": -6.93503, "lon": 107.65045},
                             "progress": {"segment_kind": "road", "wp_next": 4, "wp_total": 14}},
                 "vision": {"source": "camera", "end": "length"}}
    for k, v in kw.items():
        setattr(r, k, v)
    return r


def test_preroll_keeps_one_a_second_for_the_window():
    p = PreRoll(window_s=5.0, every_s=1.0)
    for i in range(100):                       # 10 fps for 10 s
        p.add(i * 0.1, bytes([i]))
    taken = p.taken(9.95)
    ages = [a for a, _ in taken]
    assert ages == sorted(ages) and ages[-1] == 0 and ages[0] >= -5
    assert 5 <= len(taken) <= 6


def test_reason_and_note_latest_wins():
    r = _rec()
    r.apply({"event": "reason", "reason": "obstacle", "note": "a"})
    r.apply({"event": "reason", "reason": "wrong_path", "note": "took the left fork | again"})
    assert r.reason == "wrong_path" and r.note.startswith("took the left fork")
    assert "took the left fork / again" in r.md_row()


def test_distance_odom_first_then_gps():
    r = _rec()
    r.samples = [Sample(t=0, x=0.0, y=0.0), Sample(t=1, x=3.0, y=4.0), Sample(t=2, x=3.0, y=10.0)]
    assert abs(r.distance_m() - 11.0) < 1e-6
    r.samples = [Sample(t=0, lat=-6.935, lon=107.650), Sample(t=1, lat=-6.9351, lon=107.650)]
    assert 10.0 < r.distance_m() < 12.5


def test_summary_and_row():
    r = _rec(reason="edge", note="")
    r.samples = [Sample(t=0, x=0, y=0, gear="D"), Sample(t=1, x=0, y=5, gear="D"), Sample(t=2, x=0, y=6, gear="R")]
    r.finish("resumed", 112.0)
    r.finish("E-STOP", 130.0)                  # the first end counts
    s = r.summary()
    assert s["outcome"] == "resumed" and s["duration_s"] == 12.0 and s["gears"] == "D-R"
    assert s["reason_text"] == "off the road"
    assert "road" in s["autonomy"] and "wp 4/14" in s["autonomy"] and "camera path" in s["autonomy"]
    row = r.md_row()
    assert row.count("|") == 10 and "-6.935030, 107.650450" in row and "6 m in 12 s, gear D-R" in row


def test_no_reason_no_fix():
    r = _rec()
    r.context = {}
    row = r.md_row()
    assert "not given" in row and "no fix" in row and "no mission" in row


def test_save_and_log(tmp_path):
    root = str(tmp_path / "overrides")
    r = _rec(reason="obstacle")
    r.samples = [Sample(t=0.0, x=1.0, y=2.0, lat=-6.9, lon=107.6, gear="D", thr=40, steer=-10)]
    d = save(root, r, {"before_0s.jpg": b"\xff\xd8jpeg", "empty.jpg": b""})
    assert os.path.isfile(os.path.join(d, "before_0s.jpg")) and not os.path.exists(os.path.join(d, "empty.jpg"))
    ev = json.load(open(os.path.join(d, "event.json")))
    assert ev["summary"]["id"] == "ovabc" and ev["context"]["vision"]["source"] == "camera"
    csv = open(os.path.join(d, "track.csv")).read().splitlines()
    assert csv[0].startswith("t,x,y,yaw_deg,lat,lon") and csv[1].split(",")[7] == "D"
    r.finish("resumed", 105.0)
    append_log(root, r)
    append_log(root, r)
    log = open(os.path.join(root, "LOG.md")).read()
    assert log.startswith(LOG_HEAD) and log.count(LOG_HEAD) == 1 and log.count(r.folder) == 4   # 2 rows, link + text
    lines = open(os.path.join(root, "index.jsonl")).read().splitlines()
    assert len(lines) == 2 and json.loads(lines[0])["reason"] == "obstacle"


def test_track_csv_empty_cells():
    out = track_csv([Sample(t=0.5)])
    assert out.splitlines()[1] == "0.5,,,,,,,,0,0,0,0"


def test_path_points_thinned():
    poses = [SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=i * 0.1, y=0.0))) for i in range(1000)]
    pts = path_points(poses, limit=300)
    assert len(pts) <= 301 and pts[0] == [0.0, 0.0] and pts[-1] == [99.9, 0.0]
