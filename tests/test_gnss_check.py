"""gnss_check.py and the gnss_logger live quality line (no GPS hardware)."""
import json
import math
import subprocess
import sys

import numpy as np

from scripts.gnss_check import load, summarise, verdict
from scripts.gnss_logger import quality_text

LAT0, LON0 = 32.0204, -82.2211


def _write(path, n=200, sd_m=0.005, acc=0.014, status=None, jump_after=None, jump_m=10.0):
    rng = np.random.default_rng(0)
    with open(path, "w") as f:
        for i in range(n):
            e, nn = rng.normal(0, sd_m, 2)
            if jump_after is not None and i >= jump_after:
                e += jump_m
            lat = LAT0 + math.degrees(nn / 6378137.0)
            lon = LON0 + math.degrees(e / (6378137.0 * math.cos(math.radians(LAT0))))
            msg = {"latitude": lat, "longitude": lon, "horizontal_accuracy": acc,
                   "num_satellites": 18, "status": status or {"gnss_fix_ok": True}}
            f.write(json.dumps({"mono": 100.0 + 0.4 * i, "path": "/pvt", "msg": msg}) + "\n")
        f.write('{"mono": 1, "msg": {"lat')          # torn last line


def test_summary_flags_and_accuracy(tmp_path):
    p = tmp_path / "g.jsonl"
    _write(p, status={"gnss_fix_ok": True, "diff_soln": True, "carr_soln_fixed": True})
    pos, rel, bad = load(str(p))
    assert len(pos) == 200 and bad == 1
    s = summarise(pos, rel)
    assert abs(s["rate_hz"] - 2.5) < 0.01
    assert ("carr_soln_fixed", "diff_soln", "gnss_fix_ok") in s["combos"]
    assert "RTK-like" in verdict(s)


def test_no_rtk_verdict(tmp_path):
    p = tmp_path / "g.jsonl"
    _write(p, acc=0.72, status={"gnss_fix_ok": True, "diff_soln": True})
    s = summarise(*load(str(p))[:2])
    assert "NO RTK" in verdict(s)


def test_static_and_baseline_cli(tmp_path):
    p = tmp_path / "g.jsonl"
    _write(p, n=300, sd_m=0.004, jump_after=150, jump_m=10.0)
    out = subprocess.run([sys.executable, "scripts/gnss_check.py", str(p), "--baseline",
                          "0:50", "70:110", "--taped", "10.0"],
                         capture_output=True, text=True, check=True).stdout
    assert "PASS" in out and "GPS distance 10.0" in out
    p2 = tmp_path / "s.jsonl"
    _write(p2, n=300, sd_m=0.004)
    out = subprocess.run([sys.executable, "scripts/gnss_check.py", str(p2), "--static"],
                         capture_output=True, text=True, check=True).stdout
    assert "STATIC" in out and "PASS" in out


def test_logger_quality_line_uses_only_published_fields():
    q = quality_text({"horizontal_accuracy": 0.012, "num_satellites": 17,
                      "status": {"gnss_fix_ok": True, "carr_soln_fixed": True}})
    assert "acc 1.2 cm" in q and "sats 17" in q and "carr_soln_fixed=True" in q
    q = quality_text({"horizontal_accuracy": 0.7, "status": {"diff_soln": True}})
    assert "no RTK flag" in q and "diff_soln" in q and "sats ?" in q


def _add_rel(path, n, carr):
    with open(path, "a") as f:
        for i in range(n):
            m = {"relative_pose_north": 3.0, "accuracy_north": 0.05, "accuracy_east": 0.06,
                 "rel_pos_valid": True}
            if carr:                                   # protobuf omits a zero carr_soln
                m["carr_soln"] = carr
            f.write(json.dumps({"mono": 100.0 + 0.4 * i, "path": "/relposned", "msg": m}) + "\n")


def test_relposned_carrier_solution_drives_verdict(tmp_path):
    for carr, word in ((1, "FLOAT only"), (2, "RTK FIXED 100"), (0, "NO carrier-phase")):
        p = tmp_path / f"g{carr}.jsonl"
        _write(p, acc=0.07, status={"gnss_fix_ok": True, "diff_soln": True})
        _add_rel(p, 100, carr)
        s = summarise(*load(str(p))[:2])
        assert word in verdict(s), (carr, verdict(s))


def test_logger_line_shows_float_from_relposned():
    q = quality_text({"horizontal_accuracy": 0.07, "num_satellites": 12,
                      "status": {"diff_soln": True}}, {"carr_soln": 1, "rel_pos_valid": True})
    assert q.startswith("RTK FLOAT") and "no RTK flag" not in q
    q = quality_text({"horizontal_accuracy": 0.012, "status": {}}, {"rel_pos_valid": True})
    assert q.startswith("RTK none")
