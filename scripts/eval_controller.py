#!/usr/bin/env -S python3 -u
"""
eval_controller.py — Compare a learned steering policy against pure-pursuit.

Runs both controllers on the SAME held-out episodes (identical slip, cross-slope
drift, sensor noise and dropout per seed) and prints the metrics side by side,
including a breakdown by cross-slope severity — the regime where a learned
policy is most likely to help.  This is the honest "does RL improve it?" test;
it reports the numbers either way.

Usage:
    python3 scripts/eval_controller.py --policy policies/follow.npz --episodes 200
"""
from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent.parent))

from navigation.rl_policy import MLPPolicy
from sim.evaluate import (evaluate, mpc_act_fn, per_episode, policy_act_fn,
                          pursuit_act_fn)
from sim.row_follow_env import EnvConfig, onion_bed_config, profile_config


def _write_csv(path: str, rows: list) -> None:
    cols = ["controller", "seed", "grade_drift", "slip", "xtrack_rmse_m",
            "heading_rmse_deg", "control_jerk", "success", "return", "steps"]
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k) for k in cols})


def _fmt(agg, key, scale=1.0, unit=""):
    m, s = agg[key]
    return f"{m*scale:7.2f}{unit} ± {s*scale:5.2f}"


def _row(name, agg):
    return (f"  {name:14s} "
            f"return {agg['return'][0]:+7.2f} | "
            f"xtrack {agg['xtrack_rmse_m'][0]*100:5.1f} cm | "
            f"heading {agg['heading_rmse_deg'][0]:4.1f}° | "
            f"jerk {agg['control_jerk'][0]:.3f} | "
            f"|ω| {agg['control_effort'][0]:.3f} | "
            f"success {agg['success_rate']*100:5.1f}%")


def main() -> None:
    ap = argparse.ArgumentParser(description="Compare RL steering vs pure-pursuit")
    ap.add_argument("--policy", default="", help="trained policy .npz (omit = baseline only)")
    ap.add_argument("--mpc", action="store_true", help="also evaluate the MPPI/MPC controller")
    ap.add_argument("--episodes", type=int, default=200)
    ap.add_argument("--profile", choices=["soybean", "onion", "onion_nov", "onion_dec"], default="soybean",
                    help="disturbance model to evaluate in (see train_rl.py --profile)")
    ap.add_argument("--seed-base", type=int, default=50_000)
    ap.add_argument("--csv", default="", metavar="PATH",
                    help="Write per-episode rows (controller, seed, grade_drift, slip, "
                         "xtrack, heading, jerk, success, return) for figures.")
    args = ap.parse_args()

    seeds = list(range(args.seed_base, args.seed_base + args.episodes))
    pursuit = pursuit_act_fn()
    cfg = profile_config(args.profile)
    print(f"[sim profile: {args.profile}]")

    print(f"Held-out evaluation over {len(seeds)} episodes (identical per-seed disturbances)\n")
    base = evaluate(pursuit, seeds, cfg)
    print(_row("pure-pursuit", base))

    csv_rows = []
    if args.csv:
        for r in per_episode(pursuit, seeds, cfg):
            csv_rows.append({"controller": "pursuit", **r})

    # Collect the advanced controllers requested (RL policy and/or MPC).
    contenders = []   # (label, tag, act_fn)
    if args.policy and Path(args.policy).exists():
        pol = MLPPolicy.load(args.policy)
        contenders.append(("RL policy", "rl", policy_act_fn(pol)))
    elif args.policy:
        print(f"\n  (no policy file at {args.policy} — baseline only)")
    if args.mpc:
        contenders.append(("MPC (MPPI)", "mpc", mpc_act_fn()))

    for label, tag, act in contenders:
        agg = evaluate(act, seeds, cfg)
        print(_row(label, agg))
        if args.csv:
            for r in per_episode(act, seeds, cfg):
                csv_rows.append({"controller": tag, **r})
        d = lambda k, sc=1.0: (agg[k][0] - base[k][0]) * sc
        print(f"  delta ({label} - pursuit):  "
              f"xtrack {d('xtrack_rmse_m', 100):+.2f} cm   "
              f"heading {d('heading_rmse_deg'):+.2f}°   "
              f"jerk {d('control_jerk'):+.4f}   "
              f"success {(agg['success_rate']-base['success_rate'])*100:+.1f}%   "
              f"return {d('return'):+.2f}")

        if args.profile != "soybean":
            print()
            continue          # the onion profile is flat — no cross-slope breakdown
        # Robustness by cross-slope severity (where the upgrade should earn its keep).
        print("  by cross-slope drift magnitude:")
        from sim.row_follow_env import RowFollowEnv
        probe = RowFollowEnv(EnvConfig())
        for lo, hi in [(0.0, 0.03), (0.03, 0.06), (0.06, 1.0)]:
            sel = []
            for s in seeds:
                probe.reset(seed=s)
                if lo <= abs(probe._grade) < hi:
                    sel.append(s)
            if len(sel) < 5:
                continue
            b = evaluate(pursuit, sel); r = evaluate(act, sel)
            print(f"    |drift| {lo:.2f}-{hi:.2f} m/s (n={len(sel):3d}): "
                  f"xtrack pursuit {b['xtrack_rmse_m'][0]*100:4.1f} cm  "
                  f"{tag} {r['xtrack_rmse_m'][0]*100:4.1f} cm   "
                  f"success {b['success_rate']*100:3.0f}% -> {r['success_rate']*100:3.0f}%")
        print()

    if args.csv and csv_rows:
        _write_csv(args.csv, csv_rows)
        print(f"\n  per-episode CSV → {args.csv}  ({len(csv_rows)} rows)")
        print("  figure-ready: e.g. scatter xtrack_rmse_m vs grade_drift, "
              "or box plots grouped by controller.")


if __name__ == "__main__":
    main()
