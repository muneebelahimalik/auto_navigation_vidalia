"""RL v2: robot-response simulator (onion_dec) + memory-feature policies.

Locks the two properties the field fix depends on:
  * the simulator's robot-response model reproduces the identified behaviour
    (low-gain, lagged yaw; lever-arm lateral; field control period), and the
    old profiles are untouched;
  * a v2 policy sees EXACTLY the same inputs and gets exactly the same
    clamp / slew in training (sim/gym_env.py) as on the robot
    (navigation/rl_controller.py).
"""
import math

import numpy as np
import pytest

from navigation.rl_controller import RLController
from navigation.rl_policy import OBS_V2_DIM, _OBS2_SCALE, FeatureBuilderV2, MLPPolicy
from navigation.row_perception import RowEstimate
from sim.row_follow_env import RowFollowEnv, onion_dec_config, profile_config


def test_v2_policy_save_load_roundtrip(tmp_path):
    pol = MLPPolicy(obs_dim=OBS_V2_DIM, hidden=(32, 32), seed=3, out_act="clip", obs_version=2)
    p = tmp_path / "p.npz"
    pol.save(str(p))
    back = MLPPolicy.load(str(p))
    assert back.obs_version == 2 and back.hidden == (32, 32) and back.out_act == "clip"
    x = np.linspace(-0.5, 0.5, OBS_V2_DIM)
    assert back.act(x) == pytest.approx(pol.act(x), abs=1e-12)


def test_old_policy_files_load_as_version_1():
    pol = MLPPolicy.load("policies/trainers/ppo_onion_s1.npz")
    assert pol.obs_version == 1 and pol.obs_dim == 5


def test_yaw_response_is_low_gain_and_lagged():
    """Hold full left steering: the body turns at slip × command, reached
    through the first-order lag (63 % after ~tau)."""
    cfg = onion_dec_config(slip_std=0.0, yaw_tau_lo=3.0, yaw_tau_hi=3.0, dt_jitter=0.0,
                           init_e=0.0, init_theta=0.0, max_steps=10_000, e_limit=99.0)
    env = RowFollowEnv(cfg)
    env.reset(seed=0)
    rates = []
    for _ in range(int(12.0 / cfg.dt)):
        _o, _r, _d, info = env.step(1.0)
        rates.append(info["yaw_rate"])
    final = 0.30 * 0.40
    assert rates[-1] == pytest.approx(final, rel=0.05)
    k_tau = int(round(3.0 / cfg.dt))
    assert rates[k_tau] == pytest.approx(final * (1 - math.exp(-1)), rel=0.08)


def test_lateral_measured_at_the_sensor_lever_arm():
    cfg = onion_dec_config(lever_lo=1.5, lever_hi=1.5, e_noise=0.0, theta_noise=0.0,
                           e_bias_std=0.0, th_bias_std=0.0, obs_ema=0.0,
                           init_e=0.0, init_theta=0.0)
    env = RowFollowEnv(cfg)
    env.reset(seed=0)
    env._e, env._theta = 0.02, 0.05
    obs = env._measure_v2(0.96)
    assert obs[0] == pytest.approx(0.02 + 1.5 * math.sin(0.05), abs=1e-12)


def test_old_profiles_unchanged_by_v2_fields():
    for prof in ("soybean", "onion", "onion_nov"):
        assert profile_config(prof).model_v2 is False
    a, b = RowFollowEnv(profile_config("onion_nov")), RowFollowEnv(profile_config("onion_nov"))
    oa, ob = a.reset(seed=4), b.reset(seed=4)
    assert np.array_equal(oa, ob)


def test_gym_v2_inputs_and_slew_match_the_robot_controller():
    """Drive the training env with the robot's RLController and check, step by
    step, that the policy input the env hands to the learner is exactly the
    robot's feature vector (scaled), and that the action the env applies is
    exactly the robot's slew-limited command."""
    pytest.importorskip("gymnasium")
    from sim.gym_env import RowFollowGymEnv

    pol = MLPPolicy(obs_dim=OBS_V2_DIM, hidden=(8, 8), seed=1, out_act="clip", obs_version=2)
    pol.set_params(pol.get_params() * 6.0)          # strong policy → slew binds
    slew = 0.12
    # no dropouts: on a dropout the robot falls back to pursuit (tested elsewhere)
    gym_env = RowFollowGymEnv(profile="onion_dec", obs_version=2, slew=slew / 0.40,
                              dropout_p=0.0)
    ctrl = RLController(policy=pol, max_linear=0.20, speed_conf_full=0.65,
                        max_angular_slew=slew)
    x, _ = gym_env.reset(options={"episode_seed": 123})
    core_obs = gym_env.core._last
    binds = 0
    for _ in range(150):
        est = RowEstimate(heading_error=float(core_obs[1]), lateral_offset=float(core_obs[0]),
                          confidence=float(core_obs[2]), valid=True)
        _v, w = ctrl.compute(est)
        # identical policy input (float32 in the learner)
        np.testing.assert_allclose(x, (ctrl.last_features * _OBS2_SCALE).astype(np.float32),
                                   rtol=1e-6, atol=1e-6)
        a_policy = max(-1.0, min(1.0, pol.act(ctrl.last_features)))
        if abs(a_policy - w / 0.40) > 1e-9:
            binds += 1
        x, _r, term, trunc, _info = gym_env.step(np.array([a_policy]))
        # identical applied action (after the slew limit)
        assert gym_env._applied == pytest.approx(w / 0.40, abs=1e-9)
        core_obs = gym_env.core._last
        if term or trunc:
            break
    assert binds > 0                                   # the slew was exercised


def test_feature_builder_is_the_same_object_logic_in_sim_and_robot():
    """Feeding identical (estimate, applied action) sequences to two builders
    gives identical features — no hidden per-site state."""
    rng = np.random.default_rng(0)
    a, b = FeatureBuilderV2(), FeatureBuilderV2()
    prev = 0.0
    for _ in range(50):
        e, th, act = rng.normal(0, 0.05), rng.normal(0, 0.03), rng.uniform(-0.2, 0.2)
        fa, fb = a.update(e, th, 0.96, prev), b.update(e, th, 0.96, prev)
        assert np.array_equal(fa, fb)
        prev = act
    assert fa.shape == (OBS_V2_DIM,)


def test_deployed_onion_v2_beats_pursuit_in_the_identified_sim():
    """Regression lock for the deployed policy (docs/RL_V2.md §5): on the
    field-identified robot, deployment-exact controllers, 40 fresh seeds."""
    from sim.evaluate import evaluate, field_pursuit_act_fn, field_rl_act_fn

    pol = MLPPolicy.load("policies/onion_v2.npz")
    assert pol.obs_version == 2 and pol.n_params == 1441
    cfg = profile_config("onion_dec", c_u=0.8, c_du=8.0)
    seeds = range(70_000, 70_040)
    rl = evaluate(field_rl_act_fn(pol), seeds, cfg)
    pp = evaluate(field_pursuit_act_fn(), seeds, cfg)
    assert rl["success_rate"] == 1.0
    assert rl["xtrack_rmse_m"][0] < pp["xtrack_rmse_m"][0] - 0.005
    assert rl["xtrack_steady_m"][0] < pp["xtrack_steady_m"][0]


def test_row_follow_onion_preset_defaults_to_onion_v2():
    src = open("scripts/row_follow.py").read()
    assert '"policies/onion_v2.npz" if args.preset == "onion"' in src
