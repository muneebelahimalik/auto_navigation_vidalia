# Brief for writing a conference abstract — autonomous bed following in Vidalia onions

This brief is for an assistant drafting a research-conference abstract. Every
number in it comes from the project repository (code, simulator outputs, field
run summaries) up to 2026-12-17.

**Read these first:**
- Each result is labelled **FIELD**, **SIM** or **REPLAY**. Keep the labels when writing.
- Field tracking errors are the robot's **own estimate** of its offset from the
  bed centre, **not** independent ground truth. Ground truth (tape measurements,
  RTK GPS) is planned but not yet collected.

Supporting documents in the same repository, if more detail is needed:
- `docs/SIMULATION_METHODS.md` — simulators, RL, MPC, evaluation protocol, all simulation tables
- `docs/EXPERIMENTAL_PLAN.md` — the planned field experiment design
- `docs/CHANGES_SINCE_2026-10-29.md` — field visit results, failures and fixes
- `CLAUDE.md` — full technical reference of the navigation stack

---

## 1. One-paragraph summary

A farm-ng Amiga skid-steer robot with a single tilted 3-D LiDAR (Velodyne
VLP-16 Puck Hi-Res) follows raised onion beds in Vidalia, Georgia, and turns
at the bed end into the next bed, with no GPS in the control loop.
- **Perception tracks the bed itself**, not only the plants: young onion seedlings
  are invisible to the LiDAR, so it reads the raised bed's cross-section (the
  two wheel furrows). It switches to fitting the four crop rows once they are
  visible.
- **Simulation:** a ray-cast LiDAR simulator of the bed at six growth stages
  shows bed-centre errors of ≤ 1.2–2.4 cm bias and ≤ 2.2 cm SD from bare soil
  to lodged canopy.
- **Three steering controllers** are compared on identical perception, speed law,
  safety logic and U-turn: pure pursuit with integral action, sampling-based
  MPC (MPPI) with a drift observer, and a small learned policy (385
  parameters, trained with PPO / ES / SAC in a field-calibrated simulator and
  run on the robot in NumPy).
- **Field so far:** multi-bed serpentine runs of 160–183 m beds with headland
  U-turns closed on the IMU heading. Self-estimated lateral RMSE is 6.9–8.6 cm
  and heading RMSE 2.1–2.6° at 0.19–0.20 m/s for all three controllers. MPC
  steers markedly less smoothly (jerk ≈ 4.8× pursuit). Turn failures came from
  a software state bug (fixed), a frozen IMU heading (fixed) and wheel stalls
  in wet headland soil (terrain).
- **Next:** a randomised, replicated field comparison (Graeco-Latin square) with
  tape ground truth in transplanted and direct-seeded fields.

---

## 2. Problem and motivation

- **The crop:** Vidalia onions are grown on raised beds. The robot straddles one
  bed with its wheels in the furrows on either side. Each bed is 72 in
  (1.83 m) centre-to-centre and carries **4 onion rows 11 in (0.279 m) apart**,
  with plants about 4 in (0.10 m) apart.
- **The goal:** autonomous bed following (centred on the bed) plus end-of-bed
  U-turns into the next bed, for serpentine field coverage. The intended
  application is in-field robotic operations such as laser weeding.
- **Why it is hard:**
  - Young transplants and seedlings are a few cm tall and pencil-thin, so a
    LiDAR barely sees them.
  - Later the canopy closes over the bed and hides the soil and the furrows.
  - The bed end often runs into grass or a weedy headland that looks crop-like.
  - Headlands can be wet and soft.
  - GPS-RTK may not be available or reliable on the robot (see §9), so the
    system is designed to work without GPS.

---

## 3. Platform

| Item | Value |
|---|---|
| Robot | farm-ng Amiga, 4-wheel skid-steer, wheel track 1.918 m (75.5 in) wheel centre to wheel centre |
| Computer | NVIDIA Jetson Xavier NX (6-core ARM), Ubuntu 20.04, Python 3.8; farm-ng OS 2.0 SDK (gRPC) |
| LiDAR | Velodyne VLP-16 **Puck Hi-Res** (16 beams, ±10° vertical, 1.33° spacing), 10 Hz |
| LiDAR mount | 1.035 m above ground, 15.7° nose-down, 0.9° yaw (calibrated on a flat floor from the raw ring geometry, all 14 floor rings within 0.1°) |
| Other sensors | IMU heading from the Amiga filter service (U-turn only); wheel odometry; two OAK-D cameras (not used in onion mode) |
| Software | Native Python + NumPy on the robot (no ROS needed); ROS 2 bridge only for visualisation |
| Speed | 0.20 m/s commanded; field mean 0.19 m/s |
| Loop rate | 6.5–7.7 LiDAR scans/s processed while driving (≈ 120–146 ms per loop) |

A calibration lesson worth a sentence: the sensor was first assumed to be a
standard VLP-16 (±15° beams). With the wrong beam angle table, a true 15° /
0.80 m mount reconstructed as a phantom ~22° / 1.17 m. The unit was identified
as a Hi-Res from its packet product ID, and the mount is now calibrated from
raw ring geometry, independent of the navigation code.

---

## 4. Perception — "bed mode" (`navigation/row_perception.py`)

Each scan is yaw- then tilt-corrected into the robot frame. Returns closer
than 1.5 m (the robot body) are dropped. The detector then estimates the
**lateral offset of the bed centre** and the **heading of the bed** relative to
the robot. Main components:

1. **Bed-shape (relief) tracker** — the core idea, used whenever the crop is
   invisible, weak, or disagrees with the bed:
   - Builds a cross-bed height profile from **all** LiDAR returns (top surface,
     using the 50/75/90th-percentile column heights).
   - Finds the bed centre as the midpoint of the two **shoulder edges** between
     the raised bed top and the wheel furrows (1.83 m bed pitch).
   - Treats columns with no returns as low (a canopy-shadowed furrow is a gap,
     not missing data). The two wheel furrows are the one feature present at
     every growth stage.
   - Confidence = relief contrast / 5 cm.
2. **Bed axis (heading)** — a two-pass, memoryless search over rotations
   (±20° at 2°, then ±2.5° at 0.25°) that maximises the sharpness of the
   cross-bed profile. Three cues are used: upper-surface count, crop-band
   count, and height variance. The result is low-pass filtered and limited to
   1° per scan.
3. **Ground model** — a furrow line plus the bed relief. The bed-top soil is
   measured relative to the furrow in each range bin, so a residual 1.5–2.5°
   tilt cannot lift far soil into the crop band.
4. **Crop "comb" fit** — once rows are visible, fits all **4 rows at 0.279 m**
   at once. Each (peak, slot) pair proposes a bed centre, scored by misses,
   extra rows, residual, continuity with the tracked bed, and agreement with
   the soil edges. A crop fit may steer only after about 2 s of agreeing with
   the bed **and** with ≥ 60 % of its points on the predicted row lines
   (grass at a bed end scores about 30 %).
5. **Bed-presence gate and bed-end detection:**
   - **Bed end:** the bed has ended when the smoothed relief drops below
     min(0.6 × its running baseline, 4.5 cm), or when the far half of the view
     loses its relief. The robot then reports a row end 2–3 m before the
     physical bed end, which the U-turn's straight exit leg expects.
   - **Missing fits:** a missing relief fit (2–4 scans mid-row) is not taken as
     evidence of a bed end; the estimate coasts for up to 8 scans.
   - **Memory reset:** baselines are reset at every U-turn, so each bed is
     judged on its own relief.
6. **Robustness guards:**
   - **Half-scan guard:** skips scans missing a whole left or right half.
   - **Sector dropouts:** a hole in the azimuth coverage gives no profile for
     that scan, rather than fake furrows.
   - **View quality:** confidence falls when tall plants collapse the view, so
     the robot slows and stops.
   - **Canopy-adaptive obstacle height:** the threshold sits 0.15 m above the
     measured canopy top, so tall onions don't cause false stops while a
     person still does.

A design point for the paper: perception steers by the **bed geometry**, which
exists at every growth stage, rather than by the plants, which may be
invisible, sparse or merged.

---

## 5. Navigation, safety and the headland U-turn

- **State machine:** ACQUIRE → FOLLOW → ROW_END → HEADLAND (U-turn) → FOLLOW
  next bed → … → DONE, plus OBSTACLE_WAIT and a post-turn APPROACH creep.
- **Safety monitor:** three LiDAR zones (forward 2.5 m, plus left and right
  tire corridors), which stop the robot for obstacles. In onion mode the
  obstacle height is 0.75 m forward and 0.85 m in the tire corridors, or
  canopy-adaptive.
- **Speed law:** speed scales with detection confidence, saturating at 0.65,
  and with heading error. It is rate-limited (accelerate 0.15, decelerate
  0.5 m/s²); stops are never softened. This removed brake-like jerks in the
  field: in offline replay of three runs, stops fell from 382/163/57 to
  18/15/1 and the speed coefficient of variation from 0.21–0.26 to 0.07–0.14.
- **Headland U-turn (`navigation/headland.py`), perception-closed:**
  1. Drives straight for 3.5 m past the detected row end.
  2. Drives a large-radius arc (0.915 m commanded).
  3. Measures real rotation from the **IMU heading change**. Wheel heading
     over-reports rotation by about 2× on a skid-steer.
  4. Ends the turn when the next bed is locked aligned ahead after ≥ 170° of
     rotation, or on heading alone at 178°.
  5. An arc-length cap stops the robot if the turn never completes.
  - In the field the turn lands on the bed after next (it skips one bed),
    because wheel slip widens the real radius.
  - The serpentine side is set by the operator: `--beds-left N --beds-right M`.
- **What the controllers change:** only the FOLLOW steering command (angular
  velocity). The state machine, speed law, safety and U-turn are shared and
  identical for all three.

---

## 6. Steering controllers (identical inputs; only steering differs)

| Controller | What it is | Onion field setting |
|---|---|---|
| **Pure pursuit + integral (PP)** — baseline | Geometric look-ahead (2.0 m) on the perceived bed centreline, plus a leaky, anti-windup, confidence- and rate-gated integral of the lateral offset to cancel steady drift | Default |
| **MPC (MPPI)** | Model-Predictive Path Integral control: 200 sampled steering sequences over a 2 s horizon (20 steps), rolled through a kinematic row-tracking model with online drift and slip observers; cost-weighted soft-argmin action | Sampling noise 0.10, temperature 0.1 (calmer than the default; chosen by replaying real field estimates) |
| **RL (learned policy)** | MLP 5→16→16→1, tanh, **385 parameters**. Inputs: lateral offset, heading, confidence, previous action, and a leaky drift integral. Trained in simulation; exported to NumPy, so no PyTorch on the robot | `ppo_onion_s1` (PPO with gSDE exploration, onion simulator); slew limit 0.12 rad/s per step |

**Safety wrapper for RL and MPC:**
- They only set steering; forward speed comes from the shared law.
- Pure pursuit takes over below confidence 0.35.
- Output is clamped to ±0.40 rad/s.

**How the RL policy was made:**
1. **Steering simulator:** planar kinematics with skid-steer slip,
   cross-slope drift and perception noise.
2. **Onion profile, system-identified:** the simulator was fitted to real
   pure-pursuit field telemetry (white noise plus AR(1) wandering bias on the
   lateral and heading estimates, detector smoothing). Fitted first to a
   2026-10-15 bare-bed run, then refit on two November runs (`onion_nov`).
   Pure pursuit in the fitted simulator reproduces the field run's closed-loop
   statistics within about 10 %.
3. **Reward:** alive bonus + progress − costs on offset, heading, effort
   (weight 0.8) and jerk (weight 8.0).
4. **Training study:** the same network was trained with Evolution Strategies
   (own NumPy code), Stable-Baselines3 **PPO** and **SAC**, 3 seeds each. The
   learned-steering result does not depend on one optimiser.
5. **Negative result:** PPO with default Gaussian exploration diverged under
   the jerk penalty. The noise's jerk cost (≈ 6 per step) exceeded the
   +0.5 per-step alive bonus, so leaving the row looked better than following
   it. Generalized State-Dependent Exploration (gSDE) fixed it.
6. **Policy selection:** policies are scored on 200 held-out simulator
   episodes **and** by replaying real field perception estimates through each
   controller open-loop (identical inputs). The replay exposed a sim-to-real
   gap: a soybean-trained policy steered 6.4× pursuit's effort on onion
   estimates, which is what motivated the onion-specific simulator fit.

---

## 7. Results — SIMULATION

### 7a. Perception at every growth stage (SIM; ray-cast LiDAR, real detector code)

**Ray-cast simulator** (`sim/onion_field.py`):
- **Sensor:** real VLP-16 Hi-Res beam angles at the calibrated 1.035 m / 15.7° mount.
- **Scene:** raised-bed heightfield with soil roughness, porous leaf-element
  canopy per plant, grass headland, optional weeds, stand gaps and tilt errors.

**Protocol:**
- 5 start conditions per stage: up to ±0.20 m lateral and ±6° heading.
- 60 scans at 0.2 m/s; the first 20 are not scored.

| Stage | Canopy height | Mode used | Lateral bias (cm) | Lateral SD (cm) | Worst error (cm) | Heading worst (°) | Bed end detected before the end |
|---|---|---|---|---|---|---|---|
| bare | 0 | bed shape | −1.2 … 0.0 | ≤ 0.6 | 1.7 | 0.2 | 3.6 m |
| seedling | 0.07 m | bed shape | −0.6 … 0.0 | ≤ 0.4 | 1.1 | 0.1 | 3.5 m |
| young | 0.20 m | crop comb | −0.6 … +0.2 | ≤ 0.2 | 0.9 | 0.1 | 2.3 m |
| mid | 0.35 m | bed shape | −1.1 … +0.3 | ≤ 1.1 | 3.0 | 0.2 | 2.4 m |
| mature | 0.50 m | bed shape | −1.1 … +1.4 | ≤ 1.9 | 4.9 | 0.7 | 2.7 m |
| lodged | 0.28 m (fallen) | bed shape | −1.0 … +1.2 | ≤ 2.0 | 5.1 | 0.6 | 2.7 m |

**Across all stages:**
- Confidence 1.0, with no false row ends and no scans below the follow threshold.
- After the bed end the grass headland was never followed (maximum confidence
  0.32–0.33, below the 0.35 threshold).

**Robustness suite**, all ≤ about 5 cm bias:
- weeds, 30 % stand gaps, 4 cm-high beds;
- 1.5° tilt-calibration error, azimuth-sector dropouts, ±3° weaving;
- re-entry after a U-turn at up to 0.35 m / 12°.

**Known limits:**
- A whole outer row missing under a merged canopy reads about 13 cm toward
  the remaining rows.
- Plants within about 0.17 m of the LiDAR height (≳ 0.86 m tall) collapse the
  view, and the robot stops.
- Under very tall onions the bed end is found only 1.2–1.6 m early.
- Mature/lodged bias is an under-read proportional to the offset (about ⅓),
  zero when centred.

Detector cost is 11–17 ms per scan on x86.

### 7b. Steering controllers (SIM; onion field-calibrated simulator, 200 held-out test episodes, identical disturbances per episode)

**November refit profile (`onion_nov`; the most current):**

| Controller | Cross-track RMSE (cm) | Heading RMSE (°) | Jerk |
|---|---|---|---|
| Pure pursuit + integral | 9.37 | 4.64 | 0.0074 |
| MPC (noise 0.10, temp 0.1) | **8.34** | **3.62** | 0.0196 |
| **RL `ppo_onion_s1` (field policy)** | 8.60 | 4.45 | **0.0049** |

**Training study, October onion profile** (mean ± SD over 3 training seeds;
success = never left the row, 100 % for all):

| Controller | Cross-track RMSE (cm) | Heading RMSE (°) | Jerk | Simulator steps |
|---|---|---|---|---|
| Pure pursuit + integral | 9.7 | 4.4 | 0.010 | – |
| MPC (MPPI, onion setting) | 8.1 | **3.5** | 0.031 | – |
| ES (NumPy) | **7.7 ± 0.2** | 4.2 ± 0.1 | 0.018 ± 0.002 | 19.1 M |
| PPO (SB3, gSDE) | 8.6 ± 0.4 | 4.4 ± 0.2 | 0.007 ± 0.001 | 2.0 M |
| SAC (SB3) | 8.7 ± 0.3 | 4.5 ± 0.7 | **0.005 ± 0.001** | 0.3 M |

What this shows:
- In simulation, MPC and RL track 1–2 cm better than pure pursuit.
- RL (PPO) is the smoothest; MPC has 2–4× pursuit's jerk.
- Every learned trainer beats pure pursuit on tracking in the onion profile.
- ES tracks tightest, but its policies steer aggressively on real estimates
  (see 7c).

### 7c. Real-estimate replay (REPLAY; real field perception fed open-loop to every controller)

Inputs are two MPC field runs (23 499 follow scans, 4 beds) that were **not**
used for the simulator fit. Values are ratios to pure pursuit on identical
inputs:

| Controller | Steering effort ×PP | Jerk ×PP | Peak command (rad/s) |
|---|---|---|---|
| Pure pursuit | 1.00 | 1.00 | 0.074 |
| MPC (noise 0.10, temp 0.1) | 1.67 | 4.51 | 0.143 |
| **RL `ppo_onion_s1`** | 2.77 | **0.81** | **0.074** |
| ES policies (3 seeds) | 3.8–4.2 | 1.9–2.4 | 0.21–0.26 |

Pursuit's replay reproduces its own logged commands (sanity check). Learned
policies react to estimate noise that pursuit's 2 m look-ahead filters. The
chosen PPO policy keeps jerk and peak steering at or below pursuit's.

### 7d. Field-identified robot response and RL v2 (SIM + REPLAY; not yet driven) — `docs/RL_V2.md`

**FIELD identification.** The IMU logged on 2026-12-03 shows the Amiga
turning at **0.30× the commanded rate through a ~3 s first-order lag** during
row following (R² 0.94 on 820 s of yaw). The original training simulator
assumed 0.75×, instant, and scores R² −4.6 against the same data. Also:
- the control step is 0.15 s, not 0.1 s;
- the lateral offset is measured about 1.3 m ahead of the turning centre;
- the perception heading matches the IMU yaw (1.04×, corr 0.88).

This explains the field RL's slow ~20 s weave.

**Refitted simulator `onion_dec`.** It reproduces the field RL statistics,
including the weave, and predicts pure pursuit's November field statistics
without pursuit being used in the fit.

**RL v2 (`onion_v2`).**
- Network: 1 441 parameters.
- Inputs: memory features, including low-passes of the applied steering, so
  the policy can account for the lag.
- Trained with the robot's slew limit in the loop and on a randomised robot
  response.
- Results on 500 fresh simulated episodes, deployment-exact controllers:

| Controller | True cross-track (cm) | Steady state (cm) | Jerk |
|---|---|---|---|
| Pure pursuit | 8.50 | 5.78 | 0.0043 |
| MPC | 8.87 | 6.68 | 0.0167 |
| Previous field RL (`ppo_onion_s1`) | 8.24 | 5.59 | 0.0047 |
| **RL v2 (`onion_v2`)** | **7.22** | **4.81** | 0.0078 |

- Paired against pure pursuit: −1.28 cm (95 % CI −1.38 to −1.18), better in
  91 % of episodes.
- Also best for a sluggish robot, a responsive robot and a hard post-turn
  entry.
- It loses only on the old "instant-turning" model, which the IMU rules out.
- REPLAY of the real December estimates: steering effort 1.56× pursuit, jerk
  2.2× pursuit (MPC 6.2×).

**Field confirmation is pending.**

---

## 8. Results — FIELD (Vidalia onion beds, autumn 2026)

All tracking numbers are the detector's **self-estimate** (lateral offset of
the bed centre), not ground truth.

| Date | Controller | What was driven | Self-estimated tracking | Notes |
|---|---|---|---|---|
| 2026-10-15 | PP | 150 m bare bed, seedlings invisible to LiDAR | lateral mean +0.2 cm, SD 5.7 cm; heading SD 2.0° | Entire row driven in **bed-shape mode** (relief 7.4 ± 0.7 cm, confidence 1.0) |
| 2026-10-16 | MPC / PP / RL | 194 / 128 / 71 m single rows | lateral SD 4–5 cm, heading SD 1.4–2.1° | Led to the smooth-speed fixes (§5) |
| 2026-10-29 | PP | 180 m onion row | — | Loop at 7.9 scans/s |
| 2026-11-06 | PP | 3 beds + 2 U-turns, 446 m | lateral RMSE 9.6 cm | Loop had dropped to 4 scans/s with half-scans; fixed (reader thread, SLAM off while driving) |
| **2026-11-13** | **PP** | **3 of 3 beds, 534 m (172/183/179 m), both U-turns on the IMU (177.8°, 178.0°)** | **lateral RMSE 7.6 cm** (per bed 5.6 / 8.3 / 8.4); median \|lateral\| 1.9–4.0 cm; heading RMSE 2.1° | First onion U-turns in the field. 49 min; 6.5 scans/s; 0 % half-scans; 0 obstacle stops; 0 mid-row follow losses; speed 0.19 ± 0.02 m/s |
| 2026-11-13/14 | PP, MPC, RL | Same 3 beds per controller | PP 6.9 cm (11-14, 3 of 3 beds); MPC 6.9 / 8.0 cm (beds 1–2); RL 7.1 cm | MPC and RL stopped after the 2nd U-turn: a bed-relief baseline carried over from the previous bed (software bug, fixed and confirmed on the real scans). Field MPC jerk ≈ 4.8× PP |
| 2026-12-03 | PP | 3 beds + 2 U-turns | — (summary not yet analysed) | Operator report: all beds and turns completed without intervention |
| 2026-12-03 | RL | Bed 1, 165 m | **lateral RMSE 8.6 cm**, p95 18 cm; heading RMSE 2.3°; 0 follow losses | First U-turn never ended: the IMU heading was **frozen** (filter kept publishing a constant heading for 55 s). Fixed: frozen IMU detected → wheel-heading fallback |
| 2026-12-03 | RL (re-run) | Turn 1 + bed 2 (162 m) | **lateral RMSE 8.3 cm**, heading RMSE 2.6° | Turn 1 completed at 177° on the IMU. Turn 2 stopped at a real 127°: the robot **stalled in wet headland soil** (body turned only 16 % of the commanded rotation, vs about 45 % on dry November headlands) |

**Field summary for the abstract:**
- Over more than 1.5 km of autonomous onion-bed following, all three
  controllers held a self-estimated lateral RMSE of about **7–9 cm** and
  heading RMSE of about **2–2.6°** at 0.19–0.20 m/s.
- The three controllers are within about 1–2 cm of each other in the field,
  consistent with the simulation, where they differ by 1–2 cm.
- MPC is clearly the least smooth: jerk about 4.8× pursuit in the field and
  4.5× in replay.
- The RL policy is the smoothest on real inputs.
- IMU-closed U-turns completed in the dry headlands.
- Failures had identifiable, non-controller causes:
  - a software bed-memory bug (fixed);
  - a frozen IMU heading (detected and handled now);
  - wheel stall in wet soil (terrain limit).

**Do not claim** from the field data yet:
- statistically tested controller differences (no replication or randomisation yet);
- true accuracy against ground truth;
- performance at mid/late growth stages (the field runs were early-season:
  bare beds, seedlings, young plants).

---

## 9. Ground truth and GPS status

- **Planned primary ground truth:** tape measurements from the **tire tracks** at
  stations every 10 m along each bed. The offset is (dL − dR)/2 from the outer
  onion rows. A consistency check is dL + dR ≈ 1.08 m (wheel track 1.918 m −
  outer-row spacing 0.838 m).
- **RTK GPS** (Emlid Reach RS3 base → Emlid Caster NTRIP → Amiga GPS):
  - logged read-only alongside the runs and never used for control;
  - 2026-11-06: differential only, accuracy 0.4–1.4 m;
  - 2026-12-03: **RTK FLOAT** reached (reported accuracy 6–15 cm), never FIXED;
    a 4-minute static test scattered 86 cm (95 % radius), against a pass
    threshold of < 2 cm. The receiver used only 10–12 satellites while the base
    saw 32–34.
  - Not yet ground-truth grade. Acceptance requires a FIXED solution, a static
    test < 2 cm and a taped-baseline test ±2 cm.

---

## 10. Planned field experiment (for "methods" or "ongoing work")

- **Treatments:** 3 steering controllers (PP, MPC, RL), with everything else
  frozen: one software version for the season, same preset and speed.
- **Other factors:**
  - crop establishment: transplanted vs direct-seeded;
  - growth stage, defined by measured plant height.
- **Replicate:** the **bed pass** (one traverse of one bed). Scans and tape
  stations are sub-samples, and counting them as replicates would be
  pseudo-replication.
- **Design per field visit:** 9 beds in 3 sets of 3, run over 3 sessions as a
  **Graeco-Latin square**. Rows are sessions and columns are bed sets; the
  Latin letter is the controller and the Greek letter is the run position. Over
  a visit, each controller drives every bed set, runs in every session and
  takes every run position exactly once. Labels are randomised with a recorded
  seed, and the first-turn direction is balanced over two visits.
- **Size:** 9 bed passes per controller per visit. A paired SD of about
  1.5–2 cm gives 8–14 passes per controller per condition to detect a 1.5 cm
  difference. Minimum publishable scope: 1 transplanted + 1 direct-seeded
  field × 2 stages = 36 runs.
- **Analysis:** linear mixed model on bed-pass RMSE, with field, session, bed
  set and bed as random effects. TOST equivalence test with a ±2 cm margin.
  Binomial GLMM on turn success. Bland–Altman for self-estimate vs tape. Field
  rankings compared with simulation predictions.

---

## 11. Contributions an abstract could state (accurate wording)

1. A LiDAR-only perception method that steers by the **raised-bed geometry**
   (furrow-to-furrow relief), with a 4-row crop comb when plants are visible.
   It works when young onions are invisible to the LiDAR and when the canopy
   hides the soil. Simulation: ≤ 2.4 cm bias and ≤ 2.2 cm SD across six growth
   stages. Field: 150 m on a bare bed at 5.7 cm SD with no visible crop.
2. A complete GPS-free bed-following system with IMU-closed headland U-turns,
   field-tested over multi-bed serpentine runs (534 m, 3 beds, 2 turns in one
   run).
3. A controlled comparison of pure pursuit, MPPI-MPC and a compact learned
   policy that share identical perception, speed and safety. It combines a
   field-calibrated simulator, open-loop replay of real perception, and field
   runs. Tracking differs by only 1–2 cm; smoothness differs a lot (MPC ≈ 4.5–4.8×
   pursuit's jerk, RL ≤ pursuit's on real inputs).
4. **System identification of the robot's steering response from the IMU
   logged during row following** (0.30× the command, ~3 s lag). It exposes
   the sim-to-real gap that made the learned controller weave. Retraining on
   the identified robot, with memory features, gives a learned controller
   that beats pure pursuit and MPC in simulation (−15 % true cross-track
   error); field confirmation is pending.
5. Lessons for learned control on real robots:
   - system-identifying the simulator from field telemetry;
   - selecting policies on real-estimate replay, not simulation return alone;
   - a PPO exploration failure under a jerk-penalising reward, and its gSDE fix;
   - deploying a 385-parameter policy in NumPy with a pure-pursuit fallback.
6. A replicated, randomised field protocol (Graeco-Latin square, bed pass as
   unit, tape ground truth) for comparing row-following controllers.

## 12. Limitations to acknowledge

- Field accuracy so far is the robot's own estimate; ground truth is pending.
- Field runs so far cover early growth (bare bed to young plants) in one
  location, without replication or randomisation.
- The steering simulator is first-order kinematic: no tire or terrain model,
  and slip is a per-episode constant.
- The ray-cast simulator uses idealised plant geometry; it has been validated
  against field scans only qualitatively.
- U-turns depend on headland traction; wet soil stalled the robot. The turn
  logic is the same for all controllers.
- RTK GPS has not yet reached a verified FIXED solution on this robot.

## 13. Suggested keywords

agricultural robotics; row following; raised-bed onion (*Allium cepa*);
3-D LiDAR perception; model predictive path integral control (MPPI);
reinforcement learning (PPO, gSDE); sim-to-real; headland turning;
Graeco-Latin square field design.
