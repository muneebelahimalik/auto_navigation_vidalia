#!/usr/bin/env python3
"""
gym_env.py — the steering simulator as a standard Gymnasium environment.

A thin wrapper around ``sim.row_follow_env.RowFollowEnv``: identical dynamics,
disturbance profiles and reward, exposed through the Gymnasium API so standard
RL libraries (Stable-Baselines3 PPO / SAC, ``scripts/train_sb3.py``) can train
on it and ``gymnasium.utils.env_checker`` can verify it.

  observation  5-vector [lateral, heading, confidence, prev_action, drift_integral],
               pre-scaled with the SAME encoding the deployed policy uses
               (``navigation.rl_policy.encode_obs``), so a trained network maps
               1:1 onto ``MLPPolicy`` for the robot (no PyTorch on the Jetson).
  action       1-vector in [-1, 1] = steering command / max_angular (0.40 rad/s).
  terminated   left the row (|lateral| > 0.60 m);  truncated: 20 s elapsed.

Episode disturbances (slip, cross-slope drift, noise, dropouts) are drawn from
an episode seed taken from the Gymnasium RNG, so ``reset(seed=…)`` makes runs
reproducible; ``reset(options={"episode_seed": s})`` replays exactly the
episode ``RowFollowEnv.reset(seed=s)`` would — the held-out evaluation seeds
used for every controller in the paper.
"""
from __future__ import annotations

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from navigation.rl_policy import OBS_V2_DIM, FeatureBuilderV2, _OBS2_SCALE, encode_obs
from sim.row_follow_env import EnvConfig, RowFollowEnv, profile_config

PROFILES = ("soybean", "onion", "onion_nov", "onion_dec")
OBS_BOUND = 10.0


def make_config(profile: str = "soybean", **reward_weights) -> EnvConfig:
    """Disturbance profile + optional reward-weight overrides (c_e, c_theta, c_u, c_du)."""
    if profile not in PROFILES:
        raise ValueError(f"profile must be one of {PROFILES}")
    return profile_config(profile, **reward_weights)


class RowFollowGymEnv(gym.Env):
    metadata = {"render_modes": []}

    # Wide robot-response ranges for the robustness mixture (wide_plant_p):
    # from a much more responsive robot than identified (gain 0.8, instant —
    # the old simulator's model) to more sluggish than seen.
    WIDE_PLANT = dict(slip_mean=(0.18, 0.80), yaw_tau=(0.2, 4.5), lever=(0.6, 1.8))
    _PLANT_FIELDS = ("slip_mean", "slip_std", "yaw_tau_lo", "yaw_tau_hi", "lever_lo", "lever_hi")

    def __init__(self, profile: str = "soybean", obs_version: int = 1,
                 slew: float = 0.0, randomize: dict | None = None,
                 wide_plant_p: float = 0.0, **reward_weights) -> None:
        """``obs_version`` 2: memory features (rl_policy.FeatureBuilderV2) and
        ``slew`` (max |Δaction| per step, = --rl-slew / 0.40) applied here
        exactly as RLController applies it on the robot.  ``randomize``:
        {config field: (lo, hi)} drawn uniformly per episode (domain
        randomisation over the identified uncertainty)."""
        super().__init__()
        self.profile = profile
        self.obs_version = int(obs_version)
        self.slew = float(slew)
        self.randomize = dict(randomize or {})
        self.wide_plant_p = float(wide_plant_p)
        self.base_cfg = make_config(profile, **reward_weights)
        self.core = RowFollowEnv(make_config(profile, **reward_weights))
        self._feat = FeatureBuilderV2()
        self._applied = 0.0
        dim = OBS_V2_DIM if self.obs_version == 2 else RowFollowEnv.OBS_DIM
        # Scaled inputs are ~[-1.5, 1.5] in practice; ±OBS_BOUND is a no-op clip.
        self.observation_space = spaces.Box(-OBS_BOUND, OBS_BOUND,
                                            shape=(dim,), dtype=np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(1,), dtype=np.float32)

    def _enc(self, obs: np.ndarray) -> np.ndarray:
        if self.obs_version == 2:
            f = self._feat.update(obs[0], obs[1], obs[2], self._applied) * _OBS2_SCALE
            return np.clip(f, -OBS_BOUND, OBS_BOUND).astype(np.float32)
        return np.clip(encode_obs(*obs), -OBS_BOUND, OBS_BOUND).astype(np.float32)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        if options and "episode_seed" in options:
            ep = int(options["episode_seed"])
        else:
            ep = int(self.np_random.integers(0, 2 ** 31 - 1))
        if self.randomize or self.wide_plant_p > 0:
            rng = np.random.default_rng(ep + 7_919)
            for k, (lo, hi) in self.randomize.items():
                setattr(self.core.cfg, k, float(rng.uniform(lo, hi)))
            cfg = self.core.cfg
            for k in self._PLANT_FIELDS:                 # identified ranges by default
                setattr(cfg, k, getattr(self.base_cfg, k))
            if rng.random() < self.wide_plant_p:
                W = self.WIDE_PLANT
                cfg.slip_mean, cfg.slip_std = float(rng.uniform(*W["slip_mean"])), 0.0
                cfg.yaw_tau_lo = cfg.yaw_tau_hi = float(rng.uniform(*W["yaw_tau"]))
                cfg.lever_lo = cfg.lever_hi = float(rng.uniform(*W["lever"]))
                cfg.slip_max = max(self.base_cfg.slip_max, 0.85)
        obs = self.core.reset(seed=ep)
        self._feat.reset()
        self._applied = 0.0
        return self._enc(obs), {"episode_seed": ep}

    def step(self, action):
        a = float(np.clip(np.asarray(action, dtype=np.float64).reshape(-1)[0], -1.0, 1.0))
        if self.slew > 0.0:
            a = float(np.clip(a, self._applied - self.slew, self._applied + self.slew))
        obs, reward, done, info = self.core.step(np.array([a]))
        self._applied = a
        terminated = bool(info["off_road"])
        truncated = bool(done and not terminated)
        return self._enc(obs), float(reward), terminated, truncated, info
