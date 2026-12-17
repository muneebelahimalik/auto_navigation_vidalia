#!/usr/bin/env python3
"""
evaluate.py — Shared rollout + metrics for the row-follow steering task.

Both the trainer (fitness) and the comparison harness use these so a learned
policy and the pure-pursuit baseline are measured on IDENTICAL episodes (same
seeds → same slip, grade, noise and dropout draws).
"""

from __future__ import annotations

import math

import numpy as np

from navigation.row_controller import PurePursuitController
from navigation.row_perception import RowEstimate
from sim.row_follow_env import EnvConfig, RowFollowEnv


def pursuit_act_fn(max_angular: float = 0.40):
    """Baseline steering: the real pure-pursuit controller as an env policy."""
    ctrl = PurePursuitController(max_angular=max_angular)

    def act(raw_obs) -> float:
        e, theta, conf = raw_obs[0], raw_obs[1], raw_obs[2]
        est = RowEstimate(heading_error=float(theta), lateral_offset=float(e),
                          confidence=float(conf), valid=True)
        _v, w = ctrl.compute(est)
        return float(np.clip(w / max_angular, -1.0, 1.0)) if max_angular else 0.0

    act.reset = ctrl.reset            # clear the integral between episodes
    return act


def policy_act_fn(policy):
    """A trained MLPPolicy as an env policy (carries prev-action via the obs).
    v2 (memory-feature) policies run through the robot's RLController at the
    field settings (feature builder, fallback, slew) — see field_rl_act_fn."""
    if getattr(policy, "obs_version", 1) == 2:
        return field_rl_act_fn(policy)
    return lambda raw_obs: policy.act(raw_obs)


def residual_act_fn(policy, max_angular: float = 0.40, scale: float = 0.5,
                    **pursuit_kwargs):
    """A RESIDUAL policy as an env policy: the total steering is the geometric+
    integral pure-pursuit baseline PLUS ``scale`` × the policy's delta, clipped
    to [-1, 1].  The policy therefore only has to learn the small correction ON
    TOP of a known-good baseline — it starts near the baseline's performance
    (delta≈0 at init) and can only improve, and is strictly a bounded
    perturbation of a safe geometric law.  Stateful (the baseline carries its
    integral); exposes ``.reset`` so the rollout clears it per episode."""
    from navigation.row_controller import PurePursuitController

    ctrl = PurePursuitController(max_angular=max_angular, **pursuit_kwargs)

    def act(raw_obs) -> float:
        e, theta, conf = raw_obs[0], raw_obs[1], raw_obs[2]
        est = RowEstimate(heading_error=float(theta), lateral_offset=float(e),
                          confidence=float(conf), valid=True)
        _v, w_pp = ctrl.compute(est)
        a_pp = float(np.clip(w_pp / max_angular, -1.0, 1.0)) if max_angular else 0.0
        delta = float(policy.act(raw_obs))
        return float(np.clip(a_pp + scale * delta, -1.0, 1.0))

    act.reset = ctrl.reset
    return act


def mpc_act_fn(max_angular: float = 0.40, **mpc_kwargs):
    """The MPPI controller as an env policy (stateful: warm-start + observers).

    Returns a callable with a ``.reset()`` method so the rollout can clear the
    controller's plan/observers between episodes (`rollout` calls it if present).
    """
    from navigation.row_mpc_controller import RowMPCController

    ctrl = RowMPCController(max_angular=max_angular, **mpc_kwargs)

    def act(raw_obs) -> float:
        e, theta, conf = raw_obs[0], raw_obs[1], raw_obs[2]
        est = RowEstimate(heading_error=float(theta), lateral_offset=float(e),
                          confidence=float(conf), valid=True)
        _v, w = ctrl.compute(est)
        return float(np.clip(w / max_angular, -1.0, 1.0)) if max_angular else 0.0

    act.reset = ctrl.reset
    return act


def rollout(env: RowFollowEnv, act_fn, seed: int) -> dict:
    """One episode; returns per-episode metrics from the TRUE hidden state."""
    if hasattr(act_fn, "reset"):
        act_fn.reset()   # stateful controllers (MPC) start each episode clean
    obs = env.reset(seed=seed)
    ret = 0.0
    es, ths, acts, seen = [], [], [], []
    prev_a = 0.0
    done = False
    while not done:
        seen.append(float(obs[0]))
        a = float(np.clip(act_fn(obs), -1.0, 1.0))
        obs, r, done, info = env.step(a)
        ret += r
        es.append(info["e"]); ths.append(info["theta"]); acts.append(info["a"])
        prev_a = a
    es = np.asarray(es); ths = np.asarray(ths); acts = np.asarray(acts)
    jerk = float(np.mean(np.abs(np.diff(acts)))) if len(acts) > 1 else 0.0
    return {
        "return": ret,
        "xtrack_rmse_m": float(np.sqrt(np.mean(es ** 2))),
        "heading_rmse_deg": float(math.degrees(np.sqrt(np.mean(ths ** 2)))),
        "control_jerk": jerk,
        "control_effort": float(np.mean(np.abs(acts)) * env.cfg.w_max),   # mean |ω| rad/s
        "success": not bool(info["off_road"]),
        "steps": len(es),
        "grade_drift": float(abs(info["grade"])),   # per-episode cross-slope (m/s)
        "slip": float(info["slip"]),                # per-episode achieved-rate fraction
        # RMSE of the estimate the controller saw — what a field run's
        # summary.json reports as "xtrack" (perception noise included).
        "est_rmse_m": float(np.sqrt(np.mean(np.square(seen)))),
        # Steady state (after the first third: start-up / post-turn pull-in
        # excluded, as the field summaries exclude the first 100 scans).
        "xtrack_steady_m": float(np.sqrt(np.mean(es[len(es) // 3:] ** 2))),
        "est_steady_m": float(np.sqrt(np.mean(np.square(seen[len(seen) // 3:])))),
    }


def per_episode(act_fn, seeds, config: EnvConfig | None = None) -> list:
    """Per-episode metric rows (one dict per seed) for CSV export / figures."""
    env = RowFollowEnv(config)
    return [dict(seed=int(s), **rollout(env, act_fn, int(s))) for s in seeds]


def evaluate(act_fn, seeds, config: EnvConfig | None = None) -> dict:
    """Aggregate metrics over a fixed seed set (mean ± std)."""
    env = RowFollowEnv(config)
    rows = [rollout(env, act_fn, int(s)) for s in seeds]
    keys = ["return", "xtrack_rmse_m", "heading_rmse_deg", "control_jerk",
            "control_effort", "steps", "est_rmse_m", "xtrack_steady_m", "est_steady_m"]
    agg = {k: (float(np.mean([r[k] for r in rows])),
               float(np.std([r[k] for r in rows]))) for k in keys}
    agg["success_rate"] = float(np.mean([r["success"] for r in rows]))
    agg["n"] = len(rows)
    return agg


# ----------------------------------------------------------------------------
# Deployment-exact controllers (the robot's own classes, with the onion field
# settings: --speed 0.20, --speed-conf-full 0.65; RL with --rl-slew 0.12; MPC
# with --mpc-noise 0.10 --mpc-temp 0.1 and the preset's drift gain 0.05).
FIELD_SPEED = 0.20
FIELD_CONF_FULL = 0.65
FIELD_RL_SLEW = 0.12
FIELD_MPC = dict(noise_sigma=0.10, temperature=0.1, drift_gain=0.05)


def controller_act_fn(ctrl, max_angular: float = 0.40):
    """Any robot controller with ``compute(RowEstimate)`` (and ``reset``) as
    an env policy — the exact code that runs on the robot."""
    def act(raw_obs) -> float:
        est = RowEstimate(heading_error=float(raw_obs[1]), lateral_offset=float(raw_obs[0]),
                          confidence=float(raw_obs[2]), valid=True)
        _v, w = ctrl.compute(est)
        return float(np.clip(w / max_angular, -1.0, 1.0))

    if hasattr(ctrl, "reset"):
        act.reset = ctrl.reset
    return act


def field_pursuit_act_fn():
    return controller_act_fn(PurePursuitController(
        max_linear=FIELD_SPEED, speed_conf_full=FIELD_CONF_FULL))


def field_mpc_act_fn(**overrides):
    from navigation.row_mpc_controller import RowMPCController
    kw = dict(FIELD_MPC, **overrides)
    return controller_act_fn(RowMPCController(
        max_linear=FIELD_SPEED, speed_conf_full=FIELD_CONF_FULL, **kw))


def field_rl_act_fn(policy, slew: float = FIELD_RL_SLEW):
    from navigation.rl_controller import RLController
    return controller_act_fn(RLController(
        policy=policy, max_linear=FIELD_SPEED, speed_conf_full=FIELD_CONF_FULL,
        max_angular_slew=slew))
