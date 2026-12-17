#!/usr/bin/env -S python3 -u
"""
train_sb3.py — Train the steering policy with standard deep-RL algorithms
(Stable-Baselines3 PPO or SAC, PyTorch) on the Gymnasium version of the
steering simulator, and export it to the robot's NumPy policy format.

Same task, reward, network and selection protocol as the Evolution-Strategies
trainer (``scripts/train_rl.py``), so the two are directly comparable:

  * environment  ``sim.gym_env.RowFollowGymEnv`` (identical dynamics/reward,
                 ``--profile soybean|onion``, reward weights ``--c-u`` etc.)
  * actor        5 → 16 → 16 → 1, tanh hidden units — exactly the deployed
                 ``MLPPolicy`` (385 parameters); the critic(s) are separate
                 networks used only during training
  * selection    every ``--eval-every`` steps the actor is exported to NumPy
                 and evaluated on the validation seeds 10000–10063 (never
                 used for training); the best export is kept
  * test         ``scripts/eval_controller.py --profile … --policy <out>``
                 on seeds 50000+ (identical per-seed disturbances for every
                 controller)

Export is exact: the deterministic PPO action is the Gaussian mean clipped to
[-1, 1] (``out_act="clip"``); the deterministic SAC action is tanh(mean)
(``out_act="tanh"``).  ``tests/test_gym_sb3.py`` checks the NumPy export
reproduces the PyTorch actor to ~1e-6.  The robot needs no PyTorch.

Usage:
    python3 scripts/train_sb3.py --algo ppo --profile soybean --c-u 0.8 --c-du 8.0 \\
        --seed 0 --timesteps 1000000 --out policies/sb3/ppo_soybean_s0.npz
Writes <out> and <out stem>_curve.csv (timesteps, wall-clock s, validation
return / cross-track / heading / jerk / success).
"""
from __future__ import annotations

import argparse
import csv
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
sys.path.insert(0, str(Path(__file__).parent.parent))

import numpy as np                                                  # noqa: E402
import torch                                                        # noqa: E402
from stable_baselines3 import PPO, SAC                              # noqa: E402
from stable_baselines3.common.callbacks import BaseCallback         # noqa: E402
from stable_baselines3.common.env_util import make_vec_env          # noqa: E402

from navigation.rl_policy import OBS_V2_DIM, MLPPolicy              # noqa: E402
from sim.evaluate import evaluate, field_rl_act_fn, policy_act_fn   # noqa: E402
from sim.gym_env import RowFollowGymEnv, make_config                # noqa: E402
from sim.row_follow_env import RowFollowEnv                         # noqa: E402

VALIDATION_SEEDS = list(range(10_000, 10_064))   # same as train_rl.py
HIDDEN = (16, 16)
OBS_VERSION = 1
FIELD_SLEW = 0.0          # rad/s per step applied at validation (v2: the robot's 0.12)

# Domain randomisation for onion_dec training (per episode, uniform): the
# perception-noise fit ±~40 % around ONION_DEC_FIT; the robot response is
# already randomised by the profile (gain 0.18-0.50, lag 1.5-4.5 s, lever
# 1.1-1.8 m, step 0.148 ± 0.015 s).
DR_ONION_DEC = dict(e_noise=(0.010, 0.030), e_bias_std=(0.025, 0.060),
                    e_bias_rho=(0.80, 0.95), theta_noise=(0.002, 0.006),
                    th_bias_std=(0.002, 0.007), obs_ema=(0.35, 0.65),
                    grade_drift_std=(0.0, 0.008))


def _linears(seq) -> list:
    return [m for m in seq if isinstance(m, torch.nn.Linear)]


def export_actor(model) -> MLPPolicy:
    """Copy the SB3 actor's weights into the robot's NumPy MLPPolicy."""
    if isinstance(model, PPO):
        hidden = _linears(model.policy.mlp_extractor.policy_net)
        out = model.policy.action_net
        out_act = "clip"
    elif isinstance(model, SAC):
        hidden = _linears(model.actor.latent_pi)
        out = model.actor.mu
        out_act = "tanh"
    else:
        raise TypeError(type(model))
    layers = hidden + [out]
    dim = OBS_V2_DIM if OBS_VERSION == 2 else RowFollowEnv.OBS_DIM
    pol = MLPPolicy(obs_dim=dim, hidden=HIDDEN, out_act=out_act, obs_version=OBS_VERSION)
    if len(layers) != len(pol._W):
        raise ValueError("actor architecture does not match MLPPolicy")
    for k, lin in enumerate(layers):
        pol._W[k] = lin.weight.detach().cpu().numpy().astype(np.float64).T.copy()
        pol._b[k] = lin.bias.detach().cpu().numpy().astype(np.float64).copy()
    return pol


ROBUST_VAL = []          # extra validation configs (--robust-val): the score is the mean


def validate(pol: MLPPolicy, cfg) -> dict:
    # v2 policies are validated through the robot's own RLController
    # (feature builder, pursuit fallback, slew) — deployment-exact.
    fn = field_rl_act_fn(pol, slew=FIELD_SLEW) if OBS_VERSION == 2 else policy_act_fn(pol)
    agg = evaluate(fn, VALIDATION_SEEDS, cfg)
    if ROBUST_VAL:
        # Robust model selection: mean return over the identified robot AND
        # both ends of its response range (one lucky checkpoint on one model
        # was the failure mode of round 2).  Reported metrics: identified case.
        rets = [agg["return"][0]] + [
            evaluate(fn, VALIDATION_SEEDS, c)["return"][0] for c in ROBUST_VAL]
        agg["return"] = (float(np.mean(rets)), 0.0)
    return {"return": agg["return"][0], "xtrack_cm": agg["xtrack_rmse_m"][0] * 100,
            "steady_cm": agg["xtrack_steady_m"][0] * 100,
            "heading_deg": agg["heading_rmse_deg"][0], "jerk": agg["control_jerk"][0],
            "effort": agg["control_effort"][0], "success": agg["success_rate"]}


class ValidateAndKeepBest(BaseCallback):
    def __init__(self, cfg, every: int, out: Path, curve: Path) -> None:
        super().__init__()
        self.cfg, self.every, self.out, self.curve = cfg, every, out, curve
        self.best = -1e18
        self.t0 = time.time()
        self._next = 0
        self.rows = []

    def _check(self) -> None:
        pol = export_actor(self.model)
        m = validate(pol, self.cfg)
        m.update(timesteps=int(self.num_timesteps), wall_s=round(time.time() - self.t0, 1))
        self.rows.append(m)
        star = ""
        if m["return"] > self.best:
            self.best = m["return"]
            pol.save(str(self.out))
            star = "  *best"
        print(f"  {m['timesteps']:>9d} steps {m['wall_s']:7.0f}s | val return {m['return']:+7.2f}"
              f" | xtrack {m['xtrack_cm']:5.1f} cm (steady {m.get('steady_cm', float('nan')):4.1f})"
              f" | heading {m['heading_deg']:4.1f}°"
              f" | jerk {m['jerk']:.3f} | success {m['success']*100:5.1f}%{star}")
        with open(self.curve, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(self.rows[0].keys()))
            w.writeheader()
            w.writerows(self.rows)

    def _on_training_start(self) -> None:
        self._check()                       # untrained policy = step 0 of the curve
        self._next = self.every

    def _on_step(self) -> bool:
        if self.num_timesteps >= self._next:
            self._check()
            self._next += self.every
        return True

    def _on_training_end(self) -> None:
        if not self.rows or self.rows[-1]["timesteps"] != self.num_timesteps:
            self._check()


def build(algo: str, env, seed: int, explore: str = "gsde"):
    """``explore`` (PPO): ``"gsde"`` = generalized State-Dependent Exploration
    (Raffin et al., 2022) with initial std e^-2 — smooth, temporally correlated
    exploration noise; ``"default"`` = SB3's independent Gaussian noise, std 1.
    With the deployed reward (jerk cost 8·Δa² per step vs a +0.5 alive bonus)
    the default noise alone costs ~6 per step, so PPO learned that leaving the
    row early pays — validation return fell (kept in
    results/trainers/ppo_default_noise_failed/)."""
    if algo == "ppo":
        sde = dict(use_sde=True, sde_sample_freq=4) if explore == "gsde" else {}
        return PPO("MlpPolicy", env, seed=seed, device="cpu", verbose=0,
                   n_steps=1024, batch_size=256, n_epochs=10, gamma=0.99,
                   gae_lambda=0.95, learning_rate=3e-4, ent_coef=0.0, clip_range=0.2,
                   **sde,
                   policy_kwargs=dict(net_arch=dict(pi=list(HIDDEN), vf=[64, 64]),
                                      activation_fn=torch.nn.Tanh,
                                      log_std_init=-2.0 if explore == "gsde" else 0.0))
    return SAC("MlpPolicy", env, seed=seed, device="cpu", verbose=0,
               buffer_size=300_000, learning_starts=5_000, batch_size=256,
               gamma=0.99, tau=0.005, learning_rate=3e-4, train_freq=1,
               gradient_steps=1, ent_coef="auto",
               policy_kwargs=dict(net_arch=dict(pi=list(HIDDEN), qf=[64, 64]),
                                  activation_fn=torch.nn.Tanh))


def main() -> None:
    ap = argparse.ArgumentParser(description="Train steering with Stable-Baselines3 PPO/SAC")
    ap.add_argument("--algo", choices=["ppo", "sac"], required=True)
    ap.add_argument("--profile", choices=["soybean", "onion", "onion_nov", "onion_dec"],
                    default="soybean")
    ap.add_argument("--obs-version", type=int, choices=[1, 2], default=1,
                    help="2 = memory features (rl_policy.FeatureBuilderV2)")
    ap.add_argument("--hidden", default="16,16", help="actor hidden sizes")
    ap.add_argument("--slew", type=float, default=0.0,
                    help="robot slew limit (rad/s per step, --rl-slew) applied in training "
                         "and validation (v2 only)")
    ap.add_argument("--dr", action="store_true",
                    help="domain-randomise the perception noise (onion_dec)")
    ap.add_argument("--wide-plant", type=float, default=0.0,
                    help="share of episodes with a wide robot-response range (onion_dec)")
    ap.add_argument("--robust-val", action="store_true",
                    help="select checkpoints on the mean validation return over the identified, "
                         "sluggish and responsive robot (onion_dec)")
    ap.add_argument("--lr-decay", action="store_true",
                    help="linear learning-rate decay to 10 %% (PPO) for a steadier final policy")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--timesteps", type=int, default=1_000_000)
    ap.add_argument("--n-envs", type=int, default=8, help="parallel envs (PPO only)")
    ap.add_argument("--eval-every", type=int, default=50_000)
    ap.add_argument("--explore", choices=["gsde", "default"], default="gsde",
                    help="PPO exploration noise (see build()); SAC uses its default")
    ap.add_argument("--c-e", type=float, default=2.0)
    ap.add_argument("--c-theta", type=float, default=0.5)
    ap.add_argument("--c-u", type=float, default=0.05)
    ap.add_argument("--c-du", type=float, default=0.30)
    ap.add_argument("--out", required=True)
    ap.add_argument("--curve-csv", default="", help="default: <out stem>_curve.csv")
    args = ap.parse_args()

    torch.set_num_threads(1)
    global HIDDEN, OBS_VERSION, FIELD_SLEW
    HIDDEN = tuple(int(h) for h in args.hidden.split(","))
    OBS_VERSION = args.obs_version
    FIELD_SLEW = args.slew
    weights = dict(c_e=args.c_e, c_theta=args.c_theta, c_u=args.c_u, c_du=args.c_du)
    cfg = make_config(args.profile, **weights)
    if args.robust_val:
        ROBUST_VAL[:] = [
            make_config(args.profile, slip_mean=0.20, slip_std=0.0, yaw_tau_lo=4.5,
                        yaw_tau_hi=4.5, **weights),
            make_config(args.profile, slip_mean=0.55, slip_std=0.0, slip_max=0.85,
                        yaw_tau_lo=0.8, yaw_tau_hi=0.8, **weights)]
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    curve = Path(args.curve_csv) if args.curve_csv else out.with_name(out.stem + "_curve.csv")
    curve.parent.mkdir(parents=True, exist_ok=True)

    n_envs = args.n_envs if args.algo == "ppo" else 1
    env_kw = dict(profile=args.profile, **weights)
    if args.obs_version == 2:
        env_kw.update(obs_version=2, slew=args.slew / 0.40,
                      randomize=DR_ONION_DEC if args.dr else None,
                      wide_plant_p=args.wide_plant)
    env = make_vec_env(RowFollowGymEnv, n_envs=n_envs, seed=args.seed, env_kwargs=env_kw)
    model = build(args.algo, env, args.seed, args.explore)
    if args.lr_decay and args.algo == "ppo":
        model.learning_rate = lambda progress: 3e-4 * max(0.1, progress)
        model._setup_lr_schedule()
    print(f"[{args.algo.upper()} | profile {args.profile} | seed {args.seed} | "
          f"{args.timesteps} steps | reward {weights} | explore {args.explore}]")
    cb = ValidateAndKeepBest(cfg, args.eval_every, out, curve)
    model.learn(total_timesteps=args.timesteps, callback=cb)
    print(f"\nsaved best policy -> {out}  (validation return {cb.best:+.2f}); curve -> {curve}")
    print(f"Test it: python3 scripts/eval_controller.py --profile {args.profile} "
          f"--policy {out} --mpc")


if __name__ == "__main__":
    main()
