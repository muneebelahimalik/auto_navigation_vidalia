#!/usr/bin/env -S python3 -u
"""
select_field_policy.py — score every onion steering controller the way it runs
on the robot, in the field-identified simulator and on real field estimates.

Controllers are the robot's own classes at the field settings (pursuit;
MPC --mpc-noise 0.10 --mpc-temp 0.1; RL through RLController with
--rl-slew 0.12), so the scores include the fallback, slew and clamp.

Scores
  sim       200 held-out episodes (seeds 50 000–50 199) on 'onion_dec' — the
            robot-response model identified from the IMU (sluggish low-gain
            yaw, 0.15 s step, sensor lever arm) with perception noise refit on
            the December RL runs.  TRUE error (the hidden state), all episode
            and steady state (after the first third), plus the self-estimated
            RMSE a field summary would report.
  stress    the same seeds with the robot response at both ends of its
            identified range (sluggish: gain 0.20 / lag 4.5 s; responsive:
            gain 0.45 / lag 1.5 s) and on the older 'onion_nov' sim (the
            "instant, 0.75 gain" model) — a policy must not depend on one model.
  real      logged FOLLOW estimates of field runs replayed open-loop through
            every controller: steering effort / jerk relative to pursuit.

    python3 scripts/select_field_policy.py --policy policies/onion_v2_s0.npz \\
        --telemetry run_a/telemetry.jsonl --out results/select_field_policy.md
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from navigation.rl_policy import MLPPolicy                         # noqa: E402
from navigation.row_perception import RowEstimate                  # noqa: E402
from sim.evaluate import (evaluate, field_mpc_act_fn,               # noqa: E402
                          field_pursuit_act_fn, field_rl_act_fn)
from sim.row_follow_env import profile_config                       # noqa: E402

SEEDS = list(range(50_000, 50_200))
DEFAULT_OLD = ["policies/trainers/ppo_onion_s1.npz", "policies/follow_onion.npz"]


def follow_segments(path: str, skip: int = 100):
    rows = [json.loads(l) for l in open(path) if l.strip()]
    out, cur = [], []
    for r in rows:
        if r.get("state") == "FOLLOW" and r.get("mode") != "no-bed":
            cur.append(r)
        elif cur:
            out.append(cur[skip:])
            cur = []
    if cur:
        out.append(cur[skip:])
    return [s for s in out if len(s) > 200]


def replay(act_fn, segs) -> np.ndarray:
    W = []
    for s in segs:
        if hasattr(act_fn, "reset"):
            act_fn.reset()
        for r in s:
            W.append(act_fn([r["lateral"], math.radians(r["heading_deg"]), r["conf"]]) * 0.40)
    return np.asarray(W)


def candidates(policies):
    out = [("pure pursuit", lambda: field_pursuit_act_fn()),
           ("MPC (field setting)", lambda: field_mpc_act_fn())]
    for p in policies:
        pol = MLPPolicy.load(p)
        tag = f"RL {Path(p).stem}" + (" [v2]" if pol.obs_version == 2 else "")
        out.append((tag, (lambda pol=pol: field_rl_act_fn(pol))))
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--policy", action="append", default=[], help="v2/v1 policy .npz (repeatable)")
    ap.add_argument("--no-old", action="store_true", help="skip the previous field policies")
    ap.add_argument("--telemetry", action="append", default=[], help="field telemetry.jsonl to replay")
    ap.add_argument("--episodes", type=int, default=200)
    ap.add_argument("--no-stress", action="store_true")
    ap.add_argument("--out", default="", help="also write the tables as Markdown")
    a = ap.parse_args()

    pols = ([] if a.no_old else [str(ROOT / p) for p in DEFAULT_OLD]) + a.policy
    cands = candidates(pols)
    seeds = SEEDS[:a.episodes]
    w = dict(c_u=0.8, c_du=8.0)
    sims = [("onion_dec", profile_config("onion_dec", **w))]
    if not a.no_stress:
        sims += [("sluggish", profile_config("onion_dec", slip_mean=0.20, slip_std=0.0,
                                             yaw_tau_lo=4.5, yaw_tau_hi=4.5, **w)),
                 ("responsive", profile_config("onion_dec", slip_mean=0.45, slip_std=0.0,
                                               yaw_tau_lo=1.5, yaw_tau_hi=1.5, **w)),
                 ("onion_nov (old model)", profile_config("onion_nov", **w))]
    lines = []

    def emit(s=""):
        print(s, flush=True)
        lines.append(s)

    emit(f"## Simulated, {len(seeds)} held-out episodes per controller (true error)\n")
    for sname, cfg in sims:
        emit(f"### {sname}\n")
        emit("| Controller | True xtrack (cm) | Steady xtrack (cm) | Heading (°) | "
             "Self-estimate RMSE (cm) | Jerk | Effort \\|ω\\| | Success |")
        emit("|---|---|---|---|---|---|---|---|")
        for name, make in cands:
            m = evaluate(make(), seeds, cfg)
            emit(f"| {name} | {m['xtrack_rmse_m'][0]*100:.2f} | {m['xtrack_steady_m'][0]*100:.2f} | "
                 f"{m['heading_rmse_deg'][0]:.2f} | {m['est_steady_m'][0]*100:.2f} | "
                 f"{m['control_jerk'][0]:.4f} | {m['control_effort'][0]:.4f} | "
                 f"{m['success_rate']*100:.1f} % |")
        emit()
    if a.telemetry:
        segs = [s for p in a.telemetry for s in follow_segments(p)]
        emit(f"## Real field estimates replayed open-loop ({sum(map(len, segs))} FOLLOW scans, "
             f"{len(segs)} beds)\n")
        emit("| Controller | Effort ×pursuit | Jerk ×pursuit | Peak \\|ω\\| (rad/s) |")
        emit("|---|---|---|---|")
        base = None
        for name, make in cands:
            W = replay(make(), segs)
            eff, jerk = float(np.abs(W).mean()), float(np.abs(np.diff(W)).mean())
            base = base or (eff, jerk)
            emit(f"| {name} | {eff / base[0]:.2f} | {jerk / base[1]:.2f} | {np.abs(W).max():.3f} |")
    if a.out:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text("\n".join(lines) + "\n")
        print(f"-> {a.out}")


if __name__ == "__main__":
    main()
