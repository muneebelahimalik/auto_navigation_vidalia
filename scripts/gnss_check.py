#!/usr/bin/env python3
"""
gnss_check.py — is this GPS log good enough to use as ground truth?

Reads a log written by ``scripts/gnss_logger.py`` (a FILE — it never connects
to any service, so it can run while the robot drives, or on the dev PC).
Uses only the fields the messages actually carry; nothing about the receiver
configuration is assumed.

Reports, for the position messages (those with ``latitude`` /
``longitude`` / ``horizontal_accuracy``):
  * duration, message rate, gaps;
  * the share of messages per combination of status flags, as published
    (e.g. ``diff_soln``) — any flag whose name mentions ``carr`` (carrier
    phase, i.e. RTK float / fixed) is listed explicitly;
  * reported horizontal accuracy (p5 / p50 / p95) and satellites;
  * base-relative accuracy from ``/relposned`` messages if present, and their
    carrier-phase solution ``carr_soln`` (u-blox RELPOSNED convention:
    0 none, 1 FLOAT, 2 FIXED; protobuf omits 0) — the position message's
    status flags do NOT carry it on the farm-ng GPS service;
  * a verdict.  An RTK solution normally reports ~1-3 cm accuracy; reported
    accuracy and flags are NOT proof — run the static and baseline tests:

    python3 scripts/gnss_check.py gnss/gnss_<ts>.jsonl
    # robot parked 10 min: positions must scatter < 2 cm
    python3 scripts/gnss_check.py gnss/gnss_<ts>.jsonl --static
    # antenna parked over stake A, then over stake B (taped 10.000 m apart):
    python3 scripts/gnss_check.py gnss/gnss_<ts>.jsonl --baseline 60:180 300:420 --taped 10.0
        (two time windows in seconds from the start of the log)
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter

import numpy as np

R_EARTH = 6378137.0


def load(path: str):
    pos, rel, bad = [], [], 0
    with open(path) as f:
        for line in f:
            try:
                r = json.loads(line)
            except Exception:
                bad += 1                       # torn last line etc.
                continue
            m = r.get("msg") or {}
            if "latitude" in m and "longitude" in m:
                pos.append((float(r["mono"]), m))
            elif any(k.startswith("accuracy_") for k in m):
                rel.append((float(r["mono"]), m))
    return pos, rel, bad


def local_xy(lat, lon, lat0, lon0):
    """Equirectangular east/north metres about (lat0, lon0) — fine over a field."""
    e = np.radians(lon - lon0) * R_EARTH * math.cos(math.radians(lat0))
    n = np.radians(lat - lat0) * R_EARTH
    return e, n


def flags_of(m: dict) -> tuple:
    st = m.get("status") or {}
    return tuple(sorted(k for k, v in st.items() if v not in (False, 0, None, "")))


def summarise(pos, rel) -> dict:
    t = np.array([p[0] for p in pos])
    acc = np.array([float(p[1].get("horizontal_accuracy", np.nan)) for p in pos])
    sats = np.array([float(p[1].get("num_satellites", np.nan)) for p in pos])
    combos = Counter(flags_of(p[1]) for p in pos)
    carr = Counter()
    for _, m in pos:
        for k, v in (m.get("status") or {}).items():
            if "carr" in k.lower():
                carr[f"{k}={v}"] += 1
    gaps = np.diff(t) if len(t) > 1 else np.array([0.0])
    out = dict(n=len(pos), duration_s=float(t[-1] - t[0]) if len(t) > 1 else 0.0,
               rate_hz=float((len(t) - 1) / (t[-1] - t[0])) if len(t) > 1 and t[-1] > t[0] else 0.0,
               max_gap_s=float(gaps.max()), combos=combos, carr=carr,
               acc_p=np.nanpercentile(acc, [5, 50, 95]) if np.isfinite(acc).any() else None,
               sats_p50=float(np.nanmedian(sats)) if np.isfinite(sats).any() else None)
    if rel:
        ra = np.array([max(float(m.get("accuracy_north", np.nan)), float(m.get("accuracy_east", np.nan)))
                       for _, m in rel])
        out["rel_acc_p"] = np.nanpercentile(ra, [5, 50, 95]) if np.isfinite(ra).any() else None
        out["rel_valid"] = float(np.mean([bool(m.get("rel_pos_valid")) for _, m in rel]))
        cs = Counter()
        for _, m in rel:
            try:
                cs[int(m.get("carr_soln", 0))] += 1
            except (TypeError, ValueError):
                cs["?"] += 1
        out["rel_carr"] = cs
    return out


CARR_NAMES = {0: "none", 1: "FLOAT", 2: "FIXED"}


def verdict(s: dict) -> str:
    rc = s.get("rel_carr")
    if rc:
        n = sum(rc.values())
        fixed, flt = rc.get(2, 0) / n, rc.get(1, 0) / n
        p50 = s["acc_p"][1] if s["acc_p"] is not None else float("nan")
        if fixed >= 0.95:
            head = f"RTK FIXED {100 * fixed:.0f} % of the time"
        elif fixed > 0:
            head = (f"RTK FIXED only {100 * fixed:.0f} % of the time (FLOAT {100 * flt:.0f} %) "
                    f"— use only the FIXED stretches")
        elif flt > 0:
            head = (f"RTK FLOAT only ({100 * flt:.0f} %), never FIXED — decimetre level, "
                    f"NOT ground-truth grade")
        else:
            head = "NO carrier-phase solution: differential or standalone only"
        return (f"{head}; median reported accuracy {p50 * 100:.1f} cm.  Reported values are "
                f"not proof — verify with --static and --baseline before using as ground truth.")
    rtk_fixed = any("fix" in k.lower() and "=" in k and k.split("=", 1)[1] not in ("False", "0")
                    for k in s["carr"])
    rtk_any = bool(s["carr"])
    p50 = s["acc_p"][1] if s["acc_p"] is not None else float("nan")
    if p50 <= 0.03 and (rtk_fixed or not rtk_any):
        head = "RTK-like accuracy (median ≤ 3 cm)"
    elif rtk_any:
        head = "carrier-phase flag present but accuracy not RTK-fixed level"
    else:
        head = "NO RTK: differential or standalone only"
    return (f"{head}; median reported accuracy {p50 * 100:.1f} cm.  Reported values are "
            f"not proof — verify with --static and --baseline before using as ground truth.")


def window(pos, t0, a, b):
    sel = [(t, m) for t, m in pos if a <= t - t0 <= b]
    lat = np.array([float(m["latitude"]) for _, m in sel])
    lon = np.array([float(m["longitude"]) for _, m in sel])
    return lat, lon


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("log")
    ap.add_argument("--static", action="store_true",
                    help="whole log is a parked robot: report position scatter")
    ap.add_argument("--baseline", nargs=2, metavar="A:B",
                    help="two time windows (s from log start) with the antenna over two stakes")
    ap.add_argument("--taped", type=float, default=None, help="taped stake distance (m)")
    a = ap.parse_args()

    pos, rel, bad = load(a.log)
    if not pos:
        sys.exit("no position messages (latitude/longitude) in this log")
    s = summarise(pos, rel)
    print(f"{a.log}: {s['n']} position messages over {s['duration_s'] / 60:.1f} min "
          f"({s['rate_hz']:.1f} Hz, longest gap {s['max_gap_s']:.1f} s; {bad} unreadable lines)")
    print("status flags as published (share of messages):")
    for combo, n in s["combos"].most_common():
        print(f"  {100 * n / s['n']:5.1f} %  {', '.join(combo) or '(none set)'}")
    print("carrier-phase (RTK) flags: " + (", ".join(f"{k} ({100 * n / s['n']:.0f} %)"
                                                    for k, n in s["carr"].most_common())
                                           or "none ever reported"))
    if s["acc_p"] is not None:
        p = s["acc_p"] * 100
        print(f"reported horizontal accuracy: p5 {p[0]:.1f}  p50 {p[1]:.1f}  p95 {p[2]:.1f} cm")
    if s["sats_p50"] is not None:
        print(f"satellites used (median): {s['sats_p50']:.0f}")
    if s.get("rel_acc_p") is not None:
        p = s["rel_acc_p"] * 100
        print(f"base-relative accuracy (max of N/E): p5 {p[0]:.1f}  p50 {p[1]:.1f}  p95 {p[2]:.1f} cm; "
              f"valid {100 * s['rel_valid']:.0f} %")
    if s.get("rel_carr"):
        n = sum(s["rel_carr"].values())
        print("base-relative carrier solution (carr_soln): " + ", ".join(
            f"{CARR_NAMES.get(k, k)} {100 * v / n:.0f} %" for k, v in sorted(s["rel_carr"].items(), key=str)))
    print("VERDICT: " + verdict(s))

    lat = np.array([float(m["latitude"]) for _, m in pos])
    lon = np.array([float(m["longitude"]) for _, m in pos])
    t0 = pos[0][0]
    if a.static:
        e, n = local_xy(lat, lon, lat.mean(), lon.mean())
        r = np.hypot(e - e.mean(), n - n.mean())
        print(f"STATIC: scatter east SD {e.std() * 100:.1f} cm, north SD {n.std() * 100:.1f} cm, "
              f"95 % radius {np.percentile(r, 95) * 100:.1f} cm, max {r.max() * 100:.1f} cm "
              f"→ {'PASS' if np.percentile(r, 95) < 0.02 else 'FAIL'} (needs 95 % radius < 2 cm)")
    if a.baseline:
        (w1, w2) = [tuple(float(x) for x in w.split(":")) for w in a.baseline]
        la, oa = window(pos, t0, *w1)
        lb, ob = window(pos, t0, *w2)
        if len(la) < 5 or len(lb) < 5:
            sys.exit("a baseline window has fewer than 5 fixes — check the times")
        ea, na = local_xy(la, oa, la.mean(), oa.mean())
        eb, nb = local_xy(lb, ob, la.mean(), oa.mean())
        d = math.hypot(eb.mean() - ea.mean(), nb.mean() - na.mean())
        print(f"BASELINE: stake A {len(la)} fixes (SD {np.hypot(ea.std(), na.std()) * 100:.1f} cm), "
              f"stake B {len(lb)} fixes (SD {np.hypot(eb.std(), nb.std()) * 100:.1f} cm); "
              f"GPS distance {d:.3f} m")
        if a.taped is not None:
            err = d - a.taped
            print(f"          taped {a.taped:.3f} m → error {err * 100:+.1f} cm "
                  f"→ {'PASS' if abs(err) <= 0.02 else 'FAIL'} (needs ±2 cm)")


if __name__ == "__main__":
    main()
