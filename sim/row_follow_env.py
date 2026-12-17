#!/usr/bin/env python3
"""
row_follow_env.py — Gym-style simulator for the FOLLOW steering task.

This environment models ONLY the part of the stack a learned policy is allowed
to touch: the in-row steering command (angular velocity) during FOLLOW.  The
state machine, safety monitor and headland turn are out of scope.

Dynamics (row centreline = world +Y; signs match navigation.RowEstimate):
    theta = heading_error  (+ve: row angled to the robot's right)
    e     = lateral_offset (+ve: row is to the robot's right)
    e_dot     = v * sin(theta) + grade_drift          # lateral closes via heading
    theta_dot = w_cmd * slip + process_noise          # skid-steer UNDER-rotates

The realism that makes a learned policy potentially useful (and the sim honest):
  * skid-steer slip   — commanded angular rate is only partly achieved (per
    episode `slip` < 1, matching the field U-turn finding);
  * cross-slope drift — a per-episode lateral `grade_drift` the controller must
    actively cancel (the source of the slope weaving seen in the logs);
  * sensor noise + dropout — the observation is a noisy `(e, theta)` and on some
    steps the row fix drops (low confidence, observation frozen), like the empty
    VLP-16 crop-ROI scans.

The forward speed is the SAME formula as PurePursuitController, so a policy only
ever learns steering and is compared against pure-pursuit on identical dynamics.

Reward (per step): forward progress along the row, minus quadratic costs on
lateral error, heading error, control effort and control *jerk* (the jerk term
directly targets smoothness / weaving).  Going off-row terminates with a
penalty.

API mirrors Gym without depending on it::
    obs = env.reset(seed=0)
    obs, reward, done, info = env.step(action)   # action in [-1, 1]
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from navigation.rl_policy import update_eint

# Forward-speed constants — identical to PurePursuitController so steering is
# the only difference between a learned policy and the baseline.
_MAX_LINEAR = 0.30
_MIN_LINEAR = 0.08


def speed_from(conf: float, theta_meas: float, max_linear: float = _MAX_LINEAR) -> float:
    """The pure-pursuit forward-speed law (shared with the real controller)."""
    speed_factor = conf * max(0.25, 1.0 - abs(theta_meas) / 1.0)
    return max(_MIN_LINEAR, max_linear * speed_factor)


@dataclass
class EnvConfig:
    dt: float = 0.1
    max_steps: int = 200            # 20 s episodes
    w_max: float = 0.40             # rad/s command bound (matches controller)
    e_limit: float = 0.60           # |lateral| beyond this = off-row (terminate)
    # disturbances (per-episode draws)
    slip_mean: float = 0.75         # achieved angular rate fraction
    slip_std: float = 0.12
    grade_drift_std: float = 0.035  # m/s cross-slope lateral drift (1-sigma)
    # sensor model
    e_noise: float = 0.02           # m
    # Heading-noise model, CALIBRATED FROM FIELD TELEMETRY.  On flat ground the
    # FOLLOW heading std was ~1.9° (0.033 rad); on graded/undulating ground it
    # tripled to ~5.2° (0.091 rad) because the fixed tilt correction mis-rotates
    # the PCA fit on a slope.  So the per-step heading noise is GRADE-CORRELATED:
    #   theta_noise_ep = theta_noise_base + theta_noise_grade_k · |grade_drift|
    # which reproduces both regimes (|grade|≈0 → ~0.02 rad; |grade|≈0.07 (2σ) →
    # ~0.09 rad).  Training against this teaches the policy to DISTRUST a noisy
    # heading and lean on the lateral offset — the source of the field weave.
    theta_noise: float = 0.02       # rad — base (flat-ground) heading noise
    theta_noise_grade_k: float = 1.0  # rad added per (m/s) of |grade drift|
    dropout_p: float = 0.08         # prob the row fix drops this step
    conf_hi: float = 0.92
    conf_lo: float = 0.20
    # reward weights.  A per-step ALIVE bonus dominates the tracking costs, so
    # the only way to maximise return is to stay on the row for the whole
    # episode AND minimise offset/heading/jerk — leaving off-road (which forfeits
    # all remaining alive bonuses) is never beneficial.  Without this, the agent
    # reward-hacks by driving off-row early to stop paying per-step costs.
    alive_bonus: float = 0.5
    c_e: float = 2.0
    c_theta: float = 0.5
    c_u: float = 0.05
    c_du: float = 0.30
    k_progress: float = 2.0
    offroad_penalty: float = 5.0
    # --- Optional field-profile realism (defaults = off → original sim) -----
    max_linear: float = _MAX_LINEAR  # field --speed (onion runs used 0.20)
    # Slowly-wandering measurement BIASES (AR(1)): the target the perception
    # reports wanders relative to the true path (raised-bed shoulder
    # irregularity / bed meander in the onion field; heading fit drift).
    e_bias_std: float = 0.0          # m, stationary std of the lateral bias
    e_bias_rho: float = 0.0          # per-step AR(1) coefficient
    th_bias_std: float = 0.0         # rad, stationary std of the heading bias
    th_bias_rho: float = 0.0
    # Detector smoothing: the controller sees an EMA of the raw measurement
    # (RowDetector._smooth, alpha≈0.35).  0 = raw (original sim).
    obs_ema: float = 0.0
    # --- Robot-response model "v2" (off by default → the original sim) -------
    # Identified 2026-12-17 from the 2026-12-03 field run with the IMU heading
    # logged (scripts/identify_robot_response.py): on the Amiga a small FOLLOW
    # steering command turns the body at only ~0.30× the commanded rate and
    # through a ~3 s first-order lag (R² 0.94 on 820 s of yaw; the original
    # "0.75×, instant" model scores R² < 0); the control step is ~0.15 s, not
    # 0.1 s; and the lateral offset is measured at the LiDAR, ~1.1-1.4 m ahead
    # of the turning centre (lateral estimate ≈ offset + d·heading).
    model_v2: bool = False
    slip_min: float = 0.4            # clip range of the per-episode yaw gain
    slip_max: float = 1.0
    yaw_tau_lo: float = 0.0          # per-episode yaw-response time constant (s)
    yaw_tau_hi: float = 0.0
    lever_lo: float = 0.0            # per-episode sensor lever arm d (m)
    lever_hi: float = 0.0
    dt_jitter: float = 0.0           # std of the per-step control period (s)
    dt_min: float = 0.05
    dt_max: float = 0.30
    yaw_noise: float = 0.02          # rad/s process noise on the yaw rate
    init_e: float = 0.30             # |initial lateral| bound (m)
    init_theta: float = 0.20         # |initial heading| bound (rad)
    act_slew: float = 0.0            # max |Δaction| per step applied by the env (training)


def onion_bed_config(**overrides) -> "EnvConfig":
    """Sim profile SYSTEM-IDENTIFIED from the 2026-10-15 Vidalia onion run
    (bare raised bed, robot steering by the bed relief, pursuit at 0.20 m/s).

    Parameters were fitted so that pure pursuit in this sim reproduces the
    field closed-loop statistics of the 150 m run (see
    ``scripts/calibrate_sim_from_run.py``): lateral-estimate std ≈ 5.6 cm,
    scan-to-scan lateral change ≈ 3 cm, lateral autocorrelation 0.85/0.44/0.19
    at 1/10/50 scans, heading std ≈ 2.0° with slow drift, no dropouts, a flat
    field (no cross-slope drift).  The onion bed is a different disturbance
    regime from the soybean defaults (white noise + cross-slope + 8 % dropout):
    estimate noise and slow target wander dominate.
    """
    base = dict(
        max_linear=0.20,
        grade_drift_std=0.004, theta_noise_grade_k=0.0,
        dropout_p=0.003,
        e_noise=ONION_FIT["e_noise"], theta_noise=ONION_FIT["theta_noise"],
        e_bias_std=ONION_FIT["e_bias_std"], e_bias_rho=ONION_FIT["e_bias_rho"],
        th_bias_std=ONION_FIT["th_bias_std"], th_bias_rho=ONION_FIT["th_bias_rho"],
        obs_ema=0.35,
    )
    base.update(overrides)
    return EnvConfig(**base)


# Fitted by scripts/calibrate_sim_from_run.py on the 2026-10-15 onion run.
ONION_FIT = dict(e_noise=0.0691, theta_noise=0.0192, e_bias_std=0.0223, e_bias_rho=0.9194,
                 th_bias_std=0.0022, th_bias_rho=0.9631)

# Refit 2026-11-14 on 6 beds / 2 fields / 34 916 steady FOLLOW scans: the
# 2026-11-13 and 2026-11-14 three-bed pure-pursuit runs (onions ~0.1-0.2 m,
# 1.035 m mount, 6.5-7.5 scans/s), with the detector EMA also fitted:
#   python3 scripts/calibrate_sim_from_run.py <1113>/telemetry.jsonl \
#       <1114>/telemetry.jsonl --iters 800 --seed 1 --fit-ema       (loss 0.57)
# field vs fit: lateral std 6.3 / 6.1 cm, scan-to-scan 2.4 / 2.7 cm, lateral
# autocorrelation 0.93 / 0.90 (1 scan), 0.61 / 0.41 (10 — the field estimate
# wanders more slowly than this noise model can reproduce), heading std
# 1.5° / 2.2°, |ω| 0.0080 / 0.0092 rad/s.
ONION_NOV_FIT = dict(e_noise=0.0415, theta_noise=0.0034, e_bias_std=0.0490, e_bias_rho=0.8247,
                     th_bias_std=0.0000, th_bias_rho=0.9768)
ONION_NOV_EMA = 0.3856


def onion_nov_config(**overrides) -> "EnvConfig":
    """Onion profile refit on the November 2026 field runs (see ONION_NOV_FIT);
    same structure as :func:`onion_bed_config`, new noise parameters."""
    base = dict(
        max_linear=0.20,
        grade_drift_std=0.004, theta_noise_grade_k=0.0,
        dropout_p=0.002,
        e_noise=ONION_NOV_FIT["e_noise"], theta_noise=ONION_NOV_FIT["theta_noise"],
        e_bias_std=ONION_NOV_FIT["e_bias_std"], e_bias_rho=ONION_NOV_FIT["e_bias_rho"],
        th_bias_std=ONION_NOV_FIT["th_bias_std"], th_bias_rho=ONION_NOV_FIT["th_bias_rho"],
        obs_ema=ONION_NOV_EMA,
    )
    base.update(overrides)
    return EnvConfig(**base)


# Robot response identified from the 2026-12-03 IMU log (fixed for the noise
# fit; randomised over these ranges for training — see onion_dec_config).
#   yaw gain 0.30 × command through a 3 s first-order lag (R² 0.94 on the IMU
#   yaw of an 820 s bed; headland turns: 0.31 wet, ~0.45 dry); lever arm 1.3-1.4 m
#   by regression, 1.6 m by the closed-loop fit; control step 0.148 ± 0.015 s.
ONION_DEC_PLANT = dict(slip_mean=0.30, slip_std=0.07, slip_min=0.18, slip_max=0.50,
                       yaw_tau_lo=1.5, yaw_tau_hi=4.5, lever_lo=1.1, lever_hi=1.8,
                       dt=0.148, dt_jitter=0.015, dt_min=0.11, dt_max=0.25)
# Perception noise refit 2026-12-17 with that plant HELD at its identified point
# and the field RL controller (ppo_onion_s1 + slew 0.12, the deployed code) in
# the loop, on both 2026-12-03 RL beds (11 072 steady FOLLOW scans):
#   python3 scripts/calibrate_sim_from_run.py <rl_203344> <rl_211118> \
#       --model-v2 --policy policies/trainers/ppo_onion_s1.npz --iters 700 --seed 1
# loss 0.10 (Nov fit 0.57).  field / fit: lateral std 7.3 / 6.9 cm, scan-to-scan
# 1.62 / 1.64 cm, autocorrelation 0.97/0.97 (1), 0.70/0.66 (10), −0.34/−0.26 (50),
# −0.46/−0.50 (70 — the ~20 s weave), heading std 1.9°/1.8°, |ω| 0.027/0.031.
ONION_DEC_FIT = dict(e_noise=0.0183, theta_noise=0.0037, e_bias_std=0.0429, e_bias_rho=0.8673,
                     th_bias_std=0.0041, th_bias_rho=0.9339)
ONION_DEC_EMA = 0.5014


def onion_dec_config(**overrides) -> "EnvConfig":
    """Onion profile with the robot-response model v2 (sluggish low-gain yaw,
    ~0.15 s control step, sensor lever arm) identified from the 2026-12-03 run,
    and the perception noise refit with that model in the loop."""
    base = dict(
        model_v2=True, max_steps=400, conf_hi=0.96,
        max_linear=0.20, grade_drift_std=0.004, theta_noise_grade_k=0.0,
        dropout_p=0.002, init_e=0.25, init_theta=0.15,
        e_noise=ONION_DEC_FIT["e_noise"], theta_noise=ONION_DEC_FIT["theta_noise"],
        e_bias_std=ONION_DEC_FIT["e_bias_std"], e_bias_rho=ONION_DEC_FIT["e_bias_rho"],
        th_bias_std=ONION_DEC_FIT["th_bias_std"], th_bias_rho=ONION_DEC_FIT["th_bias_rho"],
        obs_ema=ONION_DEC_EMA, **ONION_DEC_PLANT,
    )
    base.update(overrides)
    return EnvConfig(**base)


class RowFollowEnv:
    OBS_DIM = 5   # [lateral, heading, confidence, prev_action, drift_integral]
    ACT_DIM = 1   # angular command in [-1, 1]

    def __init__(self, config: EnvConfig | None = None) -> None:
        self.cfg = config or EnvConfig()
        self._rng = np.random.default_rng(0)
        self._reset_state()

    # ------------------------------------------------------------------
    def _reset_state(self) -> None:
        self._e = 0.0
        self._theta = 0.0
        self._prev_a = 0.0
        self._step = 0
        self._slip = self.cfg.slip_mean
        self._grade = 0.0
        self._theta_noise = self.cfg.theta_noise
        self._eint = 0.0
        self._frozen_obs = None
        self._eb = 0.0
        self._tb = 0.0
        self._ema = None

    # ------------------------------------------------------------------
    def reset(self, seed: int | None = None) -> np.ndarray:
        if seed is not None:
            self._rng = np.random.default_rng(seed)
        c = self.cfg
        if c.model_v2:
            return self._reset_v2()
        self._e = float(self._rng.uniform(-0.30, 0.30))
        self._theta = float(self._rng.uniform(-0.20, 0.20))
        self._prev_a = 0.0
        self._step = 0
        self._slip = float(np.clip(self._rng.normal(c.slip_mean, c.slip_std), 0.4, 1.0))
        self._grade = float(self._rng.normal(0.0, c.grade_drift_std))
        # Grade-correlated heading noise (field-calibrated, see EnvConfig).
        self._theta_noise = c.theta_noise + c.theta_noise_grade_k * abs(self._grade)
        self._eint = 0.0
        self._frozen_obs = None
        self._eb = float(self._rng.normal(0.0, c.e_bias_std)) if c.e_bias_std else 0.0
        self._tb = float(self._rng.normal(0.0, c.th_bias_std)) if c.th_bias_std else 0.0
        self._ema = None
        return self._observe(conf=c.conf_hi)

    # ------------------------------------------------------------------
    def _observe(self, conf: float) -> np.ndarray:
        c = self.cfg
        e_m = self._e + self._eb + self._rng.normal(0.0, c.e_noise)
        th_m = self._theta + self._tb + self._rng.normal(0.0, self._theta_noise)
        if c.obs_ema:
            if self._ema is None:
                self._ema = [e_m, th_m]
            else:
                a = c.obs_ema
                self._ema = [a * e_m + (1 - a) * self._ema[0],
                             a * th_m + (1 - a) * self._ema[1]]
            e_m, th_m = self._ema
        # 5th input = leaky drift integrator (RL analogue of the MPC observer).
        return np.array([e_m, th_m, conf, self._prev_a, self._eint], dtype=np.float64)

    # ------------------------------------------------------------------
    def step(self, action) -> tuple[np.ndarray, float, bool, dict]:
        c = self.cfg
        if c.model_v2:
            return self._step_v2(action)
        a = float(np.clip(np.asarray(action).reshape(-1)[0], -1.0, 1.0))
        w_cmd = a * c.w_max

        # Sensor: occasional dropout (row fix lost → low conf, stale obs).
        dropout = self._rng.random() < c.dropout_p
        conf = c.conf_lo if dropout else c.conf_hi
        if dropout and self._frozen_obs is not None:
            obs_for_speed = self._frozen_obs
        else:
            obs_for_speed = self._observe(conf=conf)
            self._frozen_obs = obs_for_speed
        theta_meas = obs_for_speed[1]

        v = speed_from(conf, theta_meas, c.max_linear)

        # Slow measurement-bias wander (field profile; no-op by default).
        if c.e_bias_std:
            self._eb = c.e_bias_rho * self._eb + c.e_bias_std * np.sqrt(
                1 - c.e_bias_rho ** 2) * self._rng.normal()
        if c.th_bias_std:
            self._tb = c.th_bias_rho * self._tb + c.th_bias_std * np.sqrt(
                1 - c.th_bias_rho ** 2) * self._rng.normal()

        # Dynamics (true state).
        w_actual = w_cmd * self._slip + self._rng.normal(0.0, 0.02)
        self._theta += w_actual * c.dt
        self._e += (v * np.sin(self._theta) + self._grade) * c.dt
        self._step += 1

        # Reward: stay-alive bonus + forward progress − quadratic tracking costs
        # (incl. control jerk for smoothness).
        progress = c.k_progress * v * np.cos(self._theta) * c.dt
        cost = (c.c_e * self._e ** 2 + c.c_theta * self._theta ** 2
                + c.c_u * a ** 2 + c.c_du * (a - self._prev_a) ** 2)
        reward = c.alive_bonus + progress - cost

        off_road = bool(abs(self._e) > c.e_limit)
        if off_road:
            reward -= c.offroad_penalty
        done = bool(off_road or self._step >= c.max_steps)

        self._prev_a = a
        # Advance the leaky drift integrator from the lateral the policy just saw
        # (same rule as the deployed controller), then expose the updated value.
        self._eint = update_eint(self._eint, float(obs_for_speed[0]))
        if dropout:
            obs = obs_for_speed.copy()
            obs[4] = self._eint
        else:
            obs = self._observe(conf=conf)          # reads the updated self._eint
        info = {"e": float(self._e), "theta": float(self._theta), "v": float(v),
                "a": a, "off_road": off_road, "slip": self._slip, "grade": self._grade}
        return obs, float(reward), bool(done), info


    # ------------------------------------------------------------------
    # Robot-response model v2 (cfg.model_v2) — see EnvConfig.
    def _reset_v2(self) -> np.ndarray:
        c, rng = self.cfg, self._rng
        self._e = float(rng.uniform(-c.init_e, c.init_e))
        self._theta = float(rng.uniform(-c.init_theta, c.init_theta))
        self._prev_a = 0.0
        self._step = 0
        self._slip = float(np.clip(rng.normal(c.slip_mean, c.slip_std), c.slip_min, c.slip_max))
        self._grade = float(rng.normal(0.0, c.grade_drift_std))
        self._theta_noise = c.theta_noise + c.theta_noise_grade_k * abs(self._grade)
        self._tau = float(rng.uniform(c.yaw_tau_lo, c.yaw_tau_hi))
        self._lever = float(rng.uniform(c.lever_lo, c.lever_hi))
        self._r = 0.0                                   # actual yaw rate (rad/s)
        self._eint = 0.0
        self._eb = float(rng.normal(0.0, c.e_bias_std)) if c.e_bias_std else 0.0
        self._tb = float(rng.normal(0.0, c.th_bias_std)) if c.th_bias_std else 0.0
        self._ema = None
        self._last = self._measure_v2(c.conf_hi)
        self._frozen_obs = self._last
        return self._last.copy()

    def _measure_v2(self, conf: float) -> np.ndarray:
        """One perception estimate per step: lateral at the sensor (lever arm),
        bias + white noise, detector EMA applied ONCE."""
        c = self.cfg
        e_m = (self._e + self._lever * np.sin(self._theta) + self._eb
               + self._rng.normal(0.0, c.e_noise))
        th_m = self._theta + self._tb + self._rng.normal(0.0, self._theta_noise)
        if c.obs_ema:
            if self._ema is None:
                self._ema = [e_m, th_m]
            else:
                a = c.obs_ema
                self._ema = [a * e_m + (1 - a) * self._ema[0], a * th_m + (1 - a) * self._ema[1]]
            e_m, th_m = self._ema
        return np.array([e_m, th_m, conf, self._prev_a, self._eint], dtype=np.float64)

    def _step_v2(self, action) -> tuple[np.ndarray, float, bool, dict]:
        c, rng = self.cfg, self._rng
        a = float(np.clip(np.asarray(action).reshape(-1)[0], -1.0, 1.0))
        if c.act_slew > 0.0:
            a = float(np.clip(a, self._prev_a - c.act_slew, self._prev_a + c.act_slew))
        dt = float(np.clip(rng.normal(c.dt, c.dt_jitter), c.dt_min, c.dt_max)) \
            if c.dt_jitter > 0 else c.dt
        # Speed from the estimate the controller just acted on (as on the robot).
        v = speed_from(self._last[2], self._last[1], c.max_linear)
        if c.e_bias_std:
            self._eb = c.e_bias_rho * self._eb + c.e_bias_std * np.sqrt(
                1 - c.e_bias_rho ** 2) * rng.normal()
        if c.th_bias_std:
            self._tb = c.th_bias_rho * self._tb + c.th_bias_std * np.sqrt(
                1 - c.th_bias_rho ** 2) * rng.normal()
        # Yaw response: first-order lag (time constant tau) toward slip × command.
        target = a * c.w_max * self._slip
        if self._tau > 0:
            self._r += (target - self._r) * dt / (self._tau + dt)
        else:
            self._r = target
        self._theta += (self._r + rng.normal(0.0, c.yaw_noise)) * dt
        self._e += (v * np.sin(self._theta) + self._grade) * dt
        self._step += 1

        progress = c.k_progress * v * np.cos(self._theta) * dt
        cost = (c.c_e * self._e ** 2 + c.c_theta * self._theta ** 2
                + c.c_u * a ** 2 + c.c_du * (a - self._prev_a) ** 2)
        reward = c.alive_bonus + progress - cost
        off_road = bool(abs(self._e) > c.e_limit)
        if off_road:
            reward -= c.offroad_penalty
        done = bool(off_road or self._step >= c.max_steps)

        self._eint = update_eint(self._eint, float(self._last[0]))
        self._prev_a = a
        if rng.random() < c.dropout_p:                 # row fix lost: stale, low conf
            obs = self._frozen_obs.copy()
            obs[2], obs[3], obs[4] = c.conf_lo, a, self._eint
        else:
            obs = self._measure_v2(c.conf_hi)
            self._frozen_obs = obs
        self._last = obs
        info = {"e": float(self._e), "theta": float(self._theta), "v": float(v), "a": a,
                "off_road": off_road, "slip": self._slip, "grade": self._grade,
                "tau": self._tau, "lever": self._lever, "dt": dt, "yaw_rate": self._r}
        return obs.copy(), float(reward), bool(done), info


PROFILE_NAMES = ("soybean", "onion", "onion_nov", "onion_dec")


def profile_config(profile: str = "soybean", **overrides) -> "EnvConfig":
    """Simulator profile by name (NumPy only): 'soybean' (defaults), 'onion'
    (2026-10-15 fit) or 'onion_nov' (2026-11 refit)."""
    if profile == "onion":
        return onion_bed_config(**overrides)
    if profile == "onion_nov":
        return onion_nov_config(**overrides)
    if profile == "onion_dec":
        return onion_dec_config(**overrides)
    if profile == "soybean":
        return EnvConfig(**overrides)
    raise ValueError(f"profile must be one of {PROFILE_NAMES}")
