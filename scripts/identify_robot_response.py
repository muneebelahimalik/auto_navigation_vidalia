#!/usr/bin/env python3
"""
identify_robot_response.py — how does the Amiga actually turn when the row
follower asks it to?  Identified from a field run's own telemetry, with the
IMU heading the U-turn logs (`filt_hdg_deg`, telemetry since 2026-12-03).

During steady FOLLOW it fits, to the IMU yaw (high-passed over 60 s so slow
bed-direction changes and gyro drift drop out):

    yaw_rate' = (gain · ω_cmd(t − delay) − yaw_rate) / tau

by grid search over gain, tau, delay, and a command dead band.  It prints the
fit (R² on yaw) next to the simulator's old "0.75 × command, instant" model,
and two perception facts the steering simulator needs:
  * perception heading vs IMU yaw (gain ≈ 1 means the heading estimate is real);
  * lateral estimate ≈ a·(robot lateral) + d·(yaw) — d is the sensor lever arm
    (the LiDAR measures the bed offset ahead of the turning centre).

Filter-service glitches (jumps > 3° in one scan, seen when the GPS state
changes) are removed before integrating.

    python3 scripts/identify_robot_response.py runs/run_rl_<ts>/telemetry.jsonl

Result on run_rl_20261203_211118 (bed 2, 820 s): gain 0.30, tau 3.0 s,
delay 0, no dead band, R² 0.94 (old model R² −4.6); heading gain 1.0
(corr 0.88); lever arm ≈ 1.3 m (robot-lateral coefficient 0.98 ≈ 1, as it
should be).  Those values are ONION_DEC_PLANT in
sim/row_follow_env.py.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from scripts.calibrate_sim_from_run import _bed_segments   # noqa: E402


def _trend(x: np.ndarray, n: int) -> np.ndarray:
    k = np.ones(n) / n
    pad = np.pad(x, (n // 2, n - n // 2 - 1), mode="edge")
    return np.convolve(pad, k, mode="valid")


def yaw_model(w, dt, gain, tau, delay, deadband):
    u = np.concatenate([np.zeros(delay), w[:len(w) - delay]]) if delay else w.copy()
    u = np.sign(u) * np.maximum(np.abs(u) - deadband, 0.0)
    r, yaw = 0.0, 0.0
    out = np.zeros(len(w))
    for k in range(1, len(w)):
        a = dt[k - 1] / (tau + dt[k - 1]) if tau > 0 else 1.0
        r += a * (gain * u[k - 1] - r)
        yaw += r * dt[k - 1]
        out[k] = yaw
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("telemetry")
    ap.add_argument("--hp", type=float, default=60.0, help="high-pass window (s)")
    a = ap.parse_args()

    rows = [json.loads(l) for l in open(a.telemetry) if l.strip()]
    segs = [b for b in _bed_segments(rows) if all("filt_hdg_deg" in r for r in b)]
    if not segs:
        raise SystemExit("no steady FOLLOW bed with filt_hdg_deg (IMU heading) in this run")
    b = max(segs, key=len)
    t = np.array([r["t"] for r in b])
    dt = np.diff(t)
    w = np.array([r["ang_cmd"] for r in b])
    v = np.array([r["lin_cmd"] for r in b])
    lat = np.array([r["lateral"] for r in b])
    hd = np.radians([r["heading_deg"] for r in b])
    p = np.unwrap(np.radians([r["filt_hdg_deg"] for r in b]))
    dp = np.diff(p)
    glitch = np.abs(dp) > math.radians(3.0)
    dp[glitch] = 0.0
    psi = np.concatenate([[0.0], np.cumsum(dp)])
    n = max(3, int(a.hp / np.median(dt)))
    target = psi - _trend(psi, n)
    print(f"{len(b)} steady FOLLOW scans, {t[-1] - t[0]:.0f} s, control step "
          f"{np.median(dt):.3f} s (p95 {np.percentile(dt, 95):.3f}); "
          f"{int(glitch.sum())} filter glitches removed")

    def r2(pred):
        pred = pred - _trend(pred, n)
        return 1.0 - np.mean((pred - target) ** 2) / np.var(target)

    best = None
    for delay in (0, 2, 4, 7, 10):
        for tau in (0.0, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0):
            for db in (0.0, 0.005, 0.01, 0.02):
                for gain in np.arange(0.10, 1.01, 0.05):
                    s = r2(yaw_model(w, dt, gain, tau, delay, db))
                    if best is None or s > best[0]:
                        best = (s, gain, tau, delay, db)
    s, gain, tau, delay, db = best
    print(f"yaw response:  gain {gain:.2f}  tau {tau:.1f} s  delay {delay * np.median(dt):.2f} s  "
          f"dead band {db:.3f} rad/s   R² {s:.2f}")
    print(f"  (old simulator model 0.75 × command, instant: R² "
          f"{r2(yaw_model(w, dt, 0.75, 0.0, 0, 0.0)):.2f})")

    yd = psi - _trend(psi, n)
    H = hd - _trend(hd, n)
    k = np.polyfit(yd, H, 1)[0]
    print(f"perception heading ≈ {k:.2f} × IMU yaw  (corr {np.corrcoef(yd, H)[0, 1]:.2f})")
    yw = np.concatenate([[0.0], np.cumsum(v[:-1] * np.sin(yd[:-1]) * dt)])
    yw = yw - _trend(yw, n)
    L = lat - _trend(lat, n)
    A = np.vstack([yw, yd, np.ones_like(yw)]).T
    c = np.linalg.lstsq(A, L, rcond=None)[0]
    print(f"lateral estimate ≈ {c[0]:+.2f}·robot lateral {c[1]:+.2f} m·yaw   "
          f"→ sensor lever arm ≈ {c[1]:.2f} m")


if __name__ == "__main__":
    main()
