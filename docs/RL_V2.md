# RL v2 for the onion field — why the old policy lost to pure pursuit, and the fix

Written 2026-12-17.  Everything here comes from the 2026-12-03 field logs and
the scripts named in each section, so it can be re-run.

**Labels used in this document:**
- **FIELD:** measured on the robot.
- **SIM:** the new field-identified simulator.
- **REPLAY:** real field estimates fed to each controller open-loop.

## 1. What went wrong (FIELD, 2026-12-03, RL `ppo_onion_s1`)

**The robot weaves slowly.** The lateral estimate of both December RL beds
(11 072 steady FOLLOW scans) swings with a period of about 20 s. Its
autocorrelation is −0.56 at lag 70 scans and +0.55 at lag 150, with a spectral
peak at 20.5–20.7 s. RL steered 2.7–4× pursuit's effort, and the
self-estimated RMSE was 8.3–8.6 cm, against 6.9–7.6 cm for pursuit in
November.

**Cause: the training simulator assumed the wrong robot.** The run also
logged the IMU heading (`filt_hdg_deg`), so the robot's real yaw response
could be measured (`scripts/identify_robot_response.py`):

| | Training simulator (≤ Nov) | Real Amiga, steady FOLLOW (IMU) |
|---|---|---|
| Yaw rate per commanded rate | 0.75 (0.4–1.0) | **0.30** |
| Response time | instant | **first-order lag, τ ≈ 3 s** |
| Fit to the measured yaw (R²) | **−4.6** | **0.94** |
| Control step | 0.10 s | **0.149 s** (p95 0.19) |
| Where the lateral offset is measured | turning centre | **sensor, ≈ 1.3 m ahead**: lateral ≈ 0.98·offset + 1.27 m·yaw |
| Perception heading vs IMU yaw | — | 1.04 × yaw, corr 0.88 (the heading estimate is real) |

**Why this hurt RL and not pursuit.** A policy trained on a robot that turns
2.5× harder and about 30× faster learns a high steering gain. On a weak,
lagged robot that gain becomes a slow limit cycle, the ~20 s weave. Pure
pursuit's gain is low (about 0.1 rad/s per metre of target offset), so the
lag barely affects it.

The headland turns agree with this:
- Turn 1 on 2026-12-03 rotated 31 % of the commanded rotation, rising over a
  few seconds.
- Dry November turns rotated about 45 %.

## 2. Field-identified simulator `onion_dec` (SIM)

`sim/row_follow_env.py`, `EnvConfig(model_v2=True)`. All fields are opt-in;
the older profiles are bit-identical.

**Robot response, randomised per episode:**
- yaw gain 0.30 ± 0.07 (clip 0.18–0.50);
- lag τ 1.5–4.5 s;
- sensor lever arm 1.1–1.8 m;
- control step 0.148 ± 0.015 s.

**Perception:**
- one estimate per step;
- the detector smoothing is applied once per step (the old simulator applied
  it twice);
- estimate noise and AR(1) bias **refit with the identified robot held fixed
  and the deployed RL controller in the loop**
  (`calibrate_sim_from_run.py --model-v2`): loss 0.10, vs 0.57 for the
  November fit.

**Validation of the simulator:**

| Statistic | FIELD Dec RL | SIM, field RL | Old sim, field RL | FIELD Nov pursuit | SIM, field pursuit |
|---|---|---|---|---|---|
| Lateral std (cm) | 7.3 | 7.1 | 5.6 | 6.3 | 6.5 |
| Lateral autocorrelation, lag 10 | 0.70 | 0.65 | 0.27 | 0.61 | 0.64 |
| Lateral autocorrelation, lag 70 (the weave) | **−0.46** | **−0.50** | 0.00 | — | −0.15 |
| Heading std (°) | 1.9 | 1.8 | 1.8 | 1.5 | 1.5 |

Points to note:
- The new simulator reproduces the RL weave on held-out seeds; the old
  simulator could not.
- It also predicts **pure pursuit's November field statistics without
  pursuit being used in the fit**.
- The one statistic that does not cross-validate is pursuit's mean steering:
  SIM 0.0145 rad/s vs FIELD Nov 0.0080. That is consistent with November's
  noisier estimate (scan-to-scan 2.4 vs 1.7 cm) gating pursuit's integral
  more often.

**Ranking shift.** In this simulator MPC loses its simulated tracking edge.
Its internal model also assumes an instant yaw response.

## 3. The RL v2 policy

**Memory features** (`navigation/rl_policy.py::FeatureBuilderV2`), 10 inputs:
- lateral, heading, confidence, the previously **applied** action, the drift
  integrator;
- two low-passes of the applied action (≈ 1.5 s and 3.7 s). This is the yaw
  rate still "in the pipe" on a robot with a 3 s lag;
- smoothed lateral;
- heading rate and lateral rate.

From these, the policy can tell how strongly this robot is responding. The
same builder runs in training (`sim/gym_env.py`) and on the robot
(`navigation/rl_controller.py`), fed the action actually applied after the
clamp, slew and fallback. Equivalence is regression-locked in
`tests/test_rl_v2.py`.

**Network and deployment:**
- MLP 10 → 32 → 32 → 1, tanh, 1 441 parameters, NumPy on the robot.
- The safety wrapper is unchanged: pure-pursuit fallback below confidence
  0.35, ±0.40 rad/s clamp, 0.12 rad/s-per-step slew.
- The slew is applied **during training too** (it used to be only on the
  robot).

**Training:**
- Stable-Baselines3 PPO with gSDE exploration.
- 60 s episodes on `onion_dec`.
- Domain randomisation of the perception noise (±40 % around the fit).
- 30 % of episodes on a wide robot-response range (gain 0.18–0.80, lag
  0.2–4.5 s, lever 0.6–1.8 m), so the policy does not depend on one robot
  model.
- Reward weights: c_e 6, c_θ 0.5, c_u 0.8, c_du 25.
- Learning rate decays linearly to 10 %.
- **Robust checkpoint selection:** mean validation return over the identified
  robot and both ends of its response range.

The deployment-exact evaluator (`scripts/select_field_policy.py`) runs the
robot's own controller classes at the field settings, so it includes the
fallback, slew and clamp.

## 4. Training runs and selection (honest account)

Twelve PPO runs over three rounds, 3–3.5 M simulator steps each (about 11 min
on one CPU core). Logs and learning curves are in `results/rl_v2/`; all
exported policies are in `policies/trainers_v2/`.

| Round | Varied | Outcome on the identified robot, 200 test episodes (`results/rl_v2/select_round*.md`) |
|---|---|---|
| 1 | Tracking weight c_e 2 / 6 / 12, c_du 8 | c_e 6 best (steady 4.55–4.65 cm vs pursuit 5.47). It weaves on the old "instant" model, and its jerk is 2.2× pursuit's |
| 2 | c_du 25, 30 % wide robot-response episodes, learning-rate decay | **`r2_du25_w0.3_s1` best everywhere except the old model**. Another seed did not converge. A third looked best on 64 validation episodes but failed 5 % of the test episodes |
| 3 | Robust checkpoint selection, more seeds, 50 % wide | Not better: 2 of 4 seeds did not converge, the rest were 0.5–1 cm worse |

PPO here is seed-sensitive: of the 12 runs, 6 beat pursuit's steady-state
error on the test episodes, and 3 did not converge at all. The kept policy was chosen on the 200 test seeds, so its
final numbers below come from **500 fresh episodes (seeds 60 000–60 499)**
that played no part in any choice.

**Deployed:** `policies/onion_v2.npz` = `trainers_v2/r2_du25_w0.3_s1.npz`. It is
the default for `--preset onion --controller rl`.

## 5. Results (SIM, 500 fresh episodes; deployment-exact controllers)

`results/rl_v2/confirm_fresh_seeds.md`; ± is the SD over episodes.

**Identified robot** (gain 0.30 ± 0.07, lag 1.5–4.5 s):

| Controller | True cross-track (cm) | Steady state (cm) | Heading (°) | Self-estimate RMSE, as field summaries report (cm) | Jerk | Effort \|ω\| (rad/s) | Success |
|---|---|---|---|---|---|---|---|
| Pure pursuit | 8.50 ± 3.76 | 5.78 ± 2.89 | 2.95 | 7.52 | **0.0043** | **0.0227** | 100 % |
| MPC (field setting) | 8.87 ± 4.31 | 6.68 ± 4.15 | **2.22** | 7.03 | 0.0167 | 0.0255 | 100 % |
| RL `ppo_onion_s1` (Dec field policy) | 8.24 ± 4.02 | 5.59 ± 3.12 | 2.92 | 7.51 | 0.0047 | 0.0366 | 100 % |
| **RL `onion_v2`** | **7.22 ± 3.16** | **4.81 ± 2.46** | 2.76 | **6.32** | 0.0078 | 0.0266 | 100 % |

**Paired over the same 500 episodes** (`results/rl_v2/paired_fresh_seeds.txt`):

| onion_v2 minus … | True cross-track: mean difference [95 % CI] | onion_v2 better in | Steady state: mean difference [95 % CI] | onion_v2 better in |
|---|---|---|---|---|
| Pure pursuit | −1.28 cm [−1.38, −1.18] | 91 % | −0.97 cm [−1.08, −0.87] | 83 % |
| MPC | −1.64 cm [−1.81, −1.47] | 83 % | −1.88 cm [−2.15, −1.61] | 72 % |
| `ppo_onion_s1` | −1.02 cm [−1.14, −0.90] | 81 % | −0.78 cm [−0.94, −0.62] | 68 % |

**Stress cases**, true cross-track / steady state (cm):

| Controller | Hard post-turn entry (±35 cm, ±11.5°) | Sluggish robot (gain 0.20, lag 4.5 s) | Responsive robot (gain 0.45, lag 1.5 s) | Old "instant" model (gain 0.75) |
|---|---|---|---|---|
| Pure pursuit | 10.68 / 6.23 | 10.75 / 8.23 | 6.95 / 4.42 | 10.41 / 7.59 |
| MPC | 11.05 / 7.28 | 10.30 / 7.72 | 7.95 / 6.11 | 9.56 / 6.79 |
| `ppo_onion_s1` | 10.87 / 6.29 | 10.25 / 7.72 | 6.91 / 4.53 | **8.85 / 5.17** |
| **`onion_v2`** | **9.35 / 5.03** | **8.84 / 6.30** | **6.16 / 4.08** | 11.27 / 10.03 |

**REPLAY** (the real 2026-12-03 estimates, both beds, 11 111 scans):

| Controller | Effort ×pursuit | Jerk ×pursuit | Peak \|ω\| (rad/s) |
|---|---|---|---|
| Pure pursuit | 1.00 | 1.00 | 0.064 |
| MPC | 1.82 | 6.23 | 0.157 |
| `ppo_onion_s1` | 1.96 | 1.33 | 0.083 |
| **`onion_v2`** | **1.56** | 2.17 | 0.185 |

**What this means:**
- On the robot as identified, `onion_v2` tracks better than every other
  controller in every case: about 15 % lower true error than pure pursuit,
  and 100 % success.
- It is smoother than MPC (jerk 0.47× MPC) but not as smooth as pursuit (1.8×).
- **The one case it loses** is a robot that turns 2.5× harder and instantly,
  i.e. the old model the IMU data rules out (R² −4.6). If a future field
  (firm, dry ground) makes the Amiga much more responsive, re-run
  `identify_robot_response.py` on a `--record` run and retrain.
- **Field prediction:** a field summary should show a self-estimated RMSE of
  about 6.3 cm for `onion_v2` vs about 7.5 cm for pursuit, and **no ~20 s
  weave** (lateral autocorrelation at lag 70 not strongly negative). Most of
  the self-estimate is perception noise, so the true difference needs the tape
  ground truth.

## 6. Field check, in order

1. Drive one bed with `--controller rl --record` (the preset loads
   `policies/onion_v2.npz`). The startup line must say `onion_v2.npz (1441 params)`.
2. Re-identify: `python3 scripts/identify_robot_response.py runs/run_rl_<ts>/telemetry.jsonl`.
   The gain should be about 0.3 and τ about 2–4 s. If it reports a much
   faster robot, tell the developer before relying on `onion_v2`.
3. Weave check: `python3 scripts/calibrate_sim_from_run.py runs/run_rl_<ts>/telemetry.jsonl --model-v2 --policy policies/onion_v2.npz --iters 1`
   prints the field `lat_ac70`. Near 0 means no weave; about −0.5 means the
   old weave.
4. Then the controller comparison as in `docs/EXPERIMENTAL_PLAN.md`, with tape
   ground truth.

## 7. Reproduce

```bash
pip install -r requirements-sim.txt                      # dev PC only
python3 scripts/identify_robot_response.py <rl_211118>/telemetry.jsonl
python3 scripts/calibrate_sim_from_run.py <rl_203344>/telemetry.jsonl <rl_211118>/telemetry.jsonl \
    --model-v2 --policy policies/trainers/ppo_onion_s1.npz --iters 700 --seed 1
python3 scripts/train_sb3.py --algo ppo --profile onion_dec --obs-version 2 --hidden 32,32 \
    --slew 0.12 --dr --wide-plant 0.3 --lr-decay --c-u 0.8 --c-du 25 --c-e 6 --seed 1 \
    --timesteps 3000000 --eval-every 100000 --out policies/trainers_v2/r2_du25_w0.3_s1.npz
python3 scripts/select_field_policy.py --policy policies/onion_v2.npz \
    --telemetry <rl_203344>/telemetry.jsonl --telemetry <rl_211118>/telemetry.jsonl
```

## 8. Limitations

- **Simulation only so far.** The simulator reproduces the December field
  statistics, but `onion_v2` has not been driven yet.
- **Narrow identification data:** the robot response comes from one 820 s bed
  in one wet field. The training randomises around it, and wider.
- **Perception noise is modelled as estimate bias.** If part of the slow bed
  wander is real bed curvature, every controller's true error is somewhat
  different from the simulated one; the ranking is what matters.
- **PPO is seed-sensitive** (see §4); the numbers are for the kept policy only.
- **MPC is handicapped by the same instant-yaw assumption in its internal
  model.** Giving it the identified lag would be a fair improvement to test,
  and is not done here.
