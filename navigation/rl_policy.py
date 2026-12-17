#!/usr/bin/env python3
"""
rl_policy.py — Tiny numpy MLP steering policy (no torch / no autograd).

A deliberately small fully-connected network maps the FOLLOW observation
``[lateral_offset, heading_error, confidence, prev_action]`` to a single steering
action in ``[-1, 1]`` (scaled to the angular-velocity bound by the controller).

Pure numpy so it deploys on the Jetson with zero extra dependencies and runs the
forward pass in microseconds.  Parameters flatten to / from a single vector so
gradient-free trainers (evolution strategies) can optimise them; weights save to
a small ``.npz``.

Observation normalisation lives here (single source of truth) so training and
deployment encode the observation identically.
"""

from __future__ import annotations

import numpy as np

# Fixed input scaling so the raw observation lands in ~[-1, 1] for the net.
#                      lateral(m)  heading(rad)  conf  prev_action  drift_integral
_OBS_SCALE = np.array([2.0,        2.5,          1.0,  1.0,         2.0], dtype=np.float64)

# Leaky drift integrator — the RL analogue of the MPC disturbance observer.
# A memoryless [e, theta, conf, prev] policy cannot cancel a STEADY cross-slope
# drift (a constant disturbance gives constant steady-state error — it always
# sags downhill).  Feeding a slow leaky integral of the lateral offset gives the
# policy a signal proportional to accumulated drift, so it can learn a steady
# counter-steer.  The SAME update runs in the sim, the eval, and the deployed
# controller, so training == deployment.
#   eint <- clip(EINT_LEAK * eint + lateral * EINT_DT, ±EINT_CLIP)
EINT_LEAK = 0.97
EINT_DT = 0.1
EINT_CLIP = 0.5


def update_eint(eint: float, lateral: float) -> float:
    """Advance the leaky drift integrator by one step (shared sim/deploy rule)."""
    v = EINT_LEAK * float(eint) + float(lateral) * EINT_DT
    return float(np.clip(v, -EINT_CLIP, EINT_CLIP))


def encode_obs(lateral: float, heading: float, conf: float, prev_action: float,
               drift_integral: float = 0.0) -> np.ndarray:
    """Raw FOLLOW observation → normalised network input (training == deploy).

    ``drift_integral`` is optional so a 4-input (pre-integrator) policy encodes
    identically to before; the 5th slot is simply dropped by ``act`` when the
    loaded network has obs_dim 4."""
    full = np.array([lateral, heading, conf, prev_action, drift_integral],
                    dtype=np.float64) * _OBS_SCALE
    return full


# ----------------------------------------------------------------------------
# Observation v2 — "memory features" (policies trained on the onion_dec sim).
#
# On the real Amiga a small steering command turns the body at ~0.3× the
# commanded rate through a ~3 s lag, so what the robot WILL do in the next
# seconds depends on the commands of the last seconds, not on the last command
# only.  A memoryless [lateral, heading, conf, prev_action, drift] policy cannot
# see that and over-steers into a slow (~20 s) weave (field 2026-12-03).  The
# v2 features give it that memory cheaply: slow and fast low-passes of the
# APPLIED action (≈ the yaw rate still "in the pipe"), a smoothed lateral, and
# the measured heading / lateral rates.  The SAME builder runs in the simulator
# (sim/gym_env.py) and on the robot (navigation/rl_controller.py), so training
# == deployment; it is updated once per control step with the estimate and the
# action actually applied at the previous step (after clamp / slew / fallback).
OBS_V2_DIM = 10
#                       e    θ    conf prev eint a_lp1 a_lp2 e_lp  θ_rate e_rate
_OBS2_SCALE = np.array([2.0, 5.0, 1.0, 1.0, 2.0, 1.0,  1.0,  2.0,  40.0,  20.0])


class FeatureBuilderV2:
    A1 = 0.10      # applied-action low-pass (≈1.5 s at 0.15 s/step)
    A2 = 0.04      # slow applied-action low-pass (≈3.7 s)
    ALP = 0.10     # lateral low-pass
    ARATE = 0.30   # heading / lateral rate smoothing

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.eint = 0.0
        self.a_lp1 = 0.0
        self.a_lp2 = 0.0
        self.e_lp = None
        self.th_prev = None
        self.e_prev = None
        self.th_rate = 0.0
        self.e_rate = 0.0

    def update(self, lateral: float, heading: float, conf: float,
               prev_applied: float) -> np.ndarray:
        e, th, a = float(lateral), float(heading), float(prev_applied)
        self.eint = update_eint(self.eint, e)
        self.a_lp1 += self.A1 * (a - self.a_lp1)
        self.a_lp2 += self.A2 * (a - self.a_lp2)
        self.e_lp = e if self.e_lp is None else self.e_lp + self.ALP * (e - self.e_lp)
        if self.th_prev is not None:
            self.th_rate += self.ARATE * ((th - self.th_prev) - self.th_rate)
            self.e_rate += self.ARATE * ((e - self.e_prev) - self.e_rate)
        self.th_prev, self.e_prev = th, e
        return np.array([e, th, float(conf), a, self.eint, self.a_lp1, self.a_lp2,
                         self.e_lp, self.th_rate, self.e_rate], dtype=np.float64)


class MLPPolicy:
    """``out_act``: how the last layer is bounded to [-1, 1] — ``"tanh"``
    (the ES-trained policies, and Stable-Baselines3 SAC's squashed mean) or
    ``"clip"`` (Stable-Baselines3 PPO's deterministic Gaussian mean, which the
    environment clips).  Stored in the .npz; old files default to tanh."""

    OUT_ACTS = ("tanh", "clip")

    def __init__(self, obs_dim: int = 4, hidden=(16, 16), seed: int = 0,
                 out_act: str = "tanh", obs_version: int = 1) -> None:
        if out_act not in self.OUT_ACTS:
            raise ValueError(f"out_act must be one of {self.OUT_ACTS}")
        if obs_version == 2 and obs_dim != OBS_V2_DIM:
            raise ValueError(f"obs_version 2 needs obs_dim {OBS_V2_DIM}")
        self.out_act = out_act
        self.obs_version = int(obs_version)
        self.obs_dim = obs_dim
        self.hidden = tuple(hidden)
        self.sizes = (obs_dim, *self.hidden, 1)
        rng = np.random.default_rng(seed)
        self._W = []
        self._b = []
        for nin, nout in zip(self.sizes[:-1], self.sizes[1:]):
            # Small init keeps the initial policy near zero steering (safe-ish).
            self._W.append(rng.normal(0.0, 0.3, size=(nin, nout)) * np.sqrt(1.0 / nin))
            self._b.append(np.zeros(nout))

    # ------------------------------------------------------------------
    def act(self, raw_obs) -> float:
        """Raw observation → steering action in [-1, 1].

        Accepts a 4- or 5-vector; the scaling is sliced to the network's input
        width so a 4-input (pre-integrator) policy and a 5-input policy both
        encode correctly from the same helper."""
        ro = np.asarray(raw_obs, dtype=np.float64).reshape(-1)[:self.obs_dim]
        x = ro * (_OBS2_SCALE if self.obs_version == 2 else _OBS_SCALE[:self.obs_dim])
        for W, b in zip(self._W[:-1], self._b[:-1]):
            x = np.tanh(x @ W + b)
        x = x @ self._W[-1] + self._b[-1]
        x = np.tanh(x) if self.out_act == "tanh" else np.clip(x, -1.0, 1.0)   # bounded
        return float(x[0])

    # ------------------------------------------------------------------
    @property
    def n_params(self) -> int:
        return sum(W.size + b.size for W, b in zip(self._W, self._b))

    def get_params(self) -> np.ndarray:
        return np.concatenate([W.ravel() for W in self._W]
                              + [b.ravel() for b in self._b])

    def set_params(self, flat) -> "MLPPolicy":
        flat = np.asarray(flat, dtype=np.float64).ravel()
        i = 0
        for k, W in enumerate(self._W):
            n = W.size
            self._W[k] = flat[i:i + n].reshape(W.shape); i += n
        for k, b in enumerate(self._b):
            n = b.size
            self._b[k] = flat[i:i + n].reshape(b.shape); i += n
        return self

    # ------------------------------------------------------------------
    def save(self, path: str) -> None:
        np.savez(path, sizes=np.array(self.sizes), params=self.get_params(),
                 out_act=np.array(self.out_act), obs_version=np.array(self.obs_version))

    @classmethod
    def load(cls, path: str) -> "MLPPolicy":
        data = np.load(path)
        sizes = [int(s) for s in data["sizes"]]
        out_act = str(data["out_act"]) if "out_act" in data.files else "tanh"
        ver = int(data["obs_version"]) if "obs_version" in data.files else 1
        pol = cls(obs_dim=sizes[0], hidden=tuple(sizes[1:-1]), out_act=out_act,
                  obs_version=ver)
        pol.set_params(data["params"])
        return pol
